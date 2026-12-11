"""Whole-fleet fuel per arm from a share-sweep tag (traffic/sweep_safety.py's counts in each cell's run.json).

    python experiments/share_sweep.py run --tag fuel-check --seeds 3 --shares 0 50 80 --arms hive hive-smooth \\
        --total 600 --minutes 6 --legs 1 --fuel-from-s 60 --jobs 15 \\
        --behaviour traffic.intent_coop:IntentCoopPolicy --driver-hook traffic.intent_coop:install
    python experiments/fuel_check.py --tag fuel-check

Every car of a seed is the same car with the same start and goals in every cell (the sweep's nested assignment), so
cells are compared within a seed. Total fuel is litres over the scored window; per 100 km divides by distance
driven, which differs between arms when the fleet moves faster or slower, so both are shown.
"""
import argparse
import json
import statistics
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
from experiments.share_sweep import OUT                                        # noqa: E402
from traffic.sweep_safety import PETROL_G_PER_L                                # noqa: E402


def cell(d):
    r = json.loads((d / 'run.json').read_text(encoding='utf-8'))
    s = r.get('extra', r)['safety'] if 'safety' not in r else r['safety']
    out = dict(collisions=s['collisions'])
    tot_g = tot_km = 0.
    for kind in ('hivemind', 'regular'):
        k = s[kind]
        g, km = k.get('fuel_g') or 0., k.get('distance_km') or 0.
        tot_g, tot_km = tot_g + g, tot_km + km
        out[kind] = dict(l=g / PETROL_G_PER_L, km=km, hard=k['hard_brakes_per_1k'], firm=k.get('firm_brakes_per_1k'))
    out['fleet'] = dict(l=tot_g / PETROL_G_PER_L, km=tot_km)
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tag', required=True)
    a = ap.parse_args()
    base = OUT / a.tag
    rows = {}
    for run in sorted(base.glob('seed-*/p*/*/run.json')):
        d = run.parent
        seed, share, arm = int(d.parent.parent.name[5:]), int(d.parent.name[1:]), d.name
        rows[(seed, share, arm)] = cell(d)
    seeds = sorted({k[0] for k in rows})
    arms = sorted({(k[1], k[2]) for k in rows})
    print(f'{"cell":<22}{"fleet L":>9}{"vs all-SUMO":>13}{"fleet L/100km":>15}{"policy L/100km":>16}{"SUMO L/100km":>14}'
          f'{"hard/1k pol":>13}{"hard/1k SUMO":>14}{"collisions":>12}')
    for share, arm in arms:
        diffs, vals = [], []
        for seed in seeds:
            c, ref = rows.get((seed, share, arm)), rows.get((seed, 0, 'none'))
            if c is None:
                continue
            vals.append(c)
            if ref is not None and ref['fleet']['l'] > 0:
                diffs.append(100. * (c['fleet']['l'] / ref['fleet']['l'] - 1.))
        if not vals:
            continue
        m = lambda f: statistics.mean(f(v) for v in vals)
        per = lambda x: 100. * x['l'] / x['km'] if x['km'] else float('nan')
        diff = f'{statistics.mean(diffs):+.1f}%' if diffs and share else '-'
        print(f'{f"{share}% {arm}":<22}{m(lambda v: v["fleet"]["l"]):>9.1f}{diff:>13}{m(lambda v: per(v["fleet"])):>15.2f}'
              f'{(m(lambda v: per(v["hivemind"])) if share else float("nan")):>16.2f}{m(lambda v: per(v["regular"])):>14.2f}'
              f'{m(lambda v: v["hivemind"]["hard"]):>13.2f}{m(lambda v: v["regular"]["hard"]):>14.2f}'
              f'{sum(v["collisions"] for v in vals):>12}')
        if len(diffs) > 1:
            print(f'{"":<22}{"":>9}{"per seed: " + ", ".join(f"{x:+.1f}" for x in diffs):>40}')
    print(f'seeds: {seeds}. Pre-parity: the base rule driver is still being fixed.')


if __name__ == '__main__':
    main()
