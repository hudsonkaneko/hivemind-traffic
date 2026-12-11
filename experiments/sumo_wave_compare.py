"""Wave smoothing on the SUMO base: paired arms on the same seeds, one table (traffic/sumo_wave.py).

Every arm is one experiments/goal_legs_run.py run (--driver sumo) with a traffic.sumo_wave layer; the same seed gives
the same cars, the same hivemind cars and the same goal sequences. Cells run side by side (`--workers`). Prints, and
writes to <out>/compare.json, each arm against Off on the same seed and car count.

    python experiments/sumo_wave_compare.py --totals 1000 1400 --seeds 1 2 3 --minutes 10 --workers 12 \
        --out outputs/sumo-wave/v01
"""
from __future__ import annotations

import argparse
import json
import os
import subprocess
import sys
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
ARMS = ('Off', 'Null', 'Wave', 'WaveLocal', 'Hive', 'HiveWave')


def cell(out, arm, total, seed, share, minutes, warmup, settings):
    path = Path(out) / f'{arm}-n{total}-s{seed}'
    if not (path / 'run.json').exists():
        path.mkdir(parents=True, exist_ok=True)
        env = dict(os.environ, SUMO_WAVE_SETTINGS=settings or '')
        with open(path / 'log.txt', 'w', encoding='utf-8') as log:
            subprocess.run([sys.executable, str(ROOT / 'experiments' / 'goal_legs_run.py'), '--share', str(share),
                            '--seed', str(seed), '--total', str(total), '--minutes', str(minutes), '--warmup',
                            str(warmup), '--behaviour', f'traffic.sumo_wave:{arm}', '--out', str(path)],
                           cwd=ROOT, env=env, stdout=log, stderr=subprocess.STDOUT, check=False)
    try:
        run = json.loads((path / 'run.json').read_text(encoding='utf-8'))
        wave = json.loads((path / 'wave_metrics.json').read_text(encoding='utf-8'))
    except Exception:
        return dict(arm=arm, total=total, seed=seed, failed=True)
    row = dict(arm=arm, total=total, seed=seed, collisions=run['sumo_collisions_total'],
               teleports=run['sumo_teleports'], missed_splits=run['missed_splits'], arrivals=run['arrivals'],
               ms_per_step=run['ms_per_step'])
    for group, g in wave['groups'].items():
        for key in ('mean_speed_m_s', 'hard_brake_steps', 'jerk_steps', 'fuel_l_per_100km'):
            row[f'{group}_{key}'] = g[key]
    return row


def pct(new, old):
    return None if not old else round(100. * (new - old) / old, 1)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--arms', nargs='+', default=['Off', 'Wave', 'Hive', 'HiveWave'], choices=ARMS)
    ap.add_argument('--totals', nargs='+', type=int, default=[1000, 1400])
    ap.add_argument('--seeds', nargs='+', type=int, default=[1, 2, 3])
    ap.add_argument('--share', type=float, default=80.)
    ap.add_argument('--minutes', type=float, default=10.)
    ap.add_argument('--warmup', type=float, default=120.)
    ap.add_argument('--settings', default='', help='JSON of smoothing settings (traffic/sumo_wave.py)')
    ap.add_argument('--workers', type=int, default=max(1, (os.cpu_count() or 2) - 2))
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    arms = list(dict.fromkeys(['Off'] + a.arms))
    cells = [(arm, n, sd) for arm in arms for n in a.totals for sd in a.seeds]    # each cell builds its own scene
    with ThreadPoolExecutor(a.workers) as pool:
        rows = list(pool.map(lambda c: cell(a.out, c[0], c[1], c[2], a.share, a.minutes, a.warmup, a.settings), cells))
    base = {(r['total'], r['seed']): r for r in rows if r['arm'] == 'Off' and not r.get('failed')}
    for r in rows:
        b = base.get((r['total'], r['seed']))
        if r.get('failed') or b is None or r['arm'] == 'Off':
            continue
        r['vs_off_pct'] = {k: pct(r[k], b[k]) for k in r if k.startswith(('hive_', 'regular_')) or k == 'arrivals'}
    Path(a.out).mkdir(parents=True, exist_ok=True)
    (Path(a.out) / 'compare.json').write_text(json.dumps(rows, indent=1), encoding='utf-8')
    for r in sorted(rows, key=lambda r: (r['total'], r['seed'], arms.index(r['arm']))):
        if r.get('failed'):
            print(f"{r['arm']:10s} n{r['total']} s{r['seed']} FAILED (see log.txt)")
            continue
        d = r.get('vs_off_pct', {})
        show = lambda k: f"{r[k]}" + (f" ({d[k]:+.1f}%)" if d.get(k) is not None else '')
        print(f"{r['arm']:10s} n{r['total']} s{r['seed']} collisions {r['collisions']} missed {r['missed_splits']} "
              f"arrivals {show('arrivals')} | hive: speed {show('hive_mean_speed_m_s')} hard brakes "
              f"{show('hive_hard_brake_steps')} jerk {show('hive_jerk_steps')} fuel {show('hive_fuel_l_per_100km')} | "
              f"regular: hard brakes {show('regular_hard_brake_steps')} fuel {show('regular_fuel_l_per_100km')}")


if __name__ == '__main__':
    main()
