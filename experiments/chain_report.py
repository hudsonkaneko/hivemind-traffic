"""Chain forming: the arms of a run side by side, paired by seed against the automated cars with nothing on.

    python experiments/chain_report.py ROOT [--base off]

ROOT holds finished sweep cells anywhere below it (every folder with a run.json; seed and arm are read from it).
Every arm must carry traffic.sumo_chain:ChainMeter so chains are counted the same way in all of them.
"""
from __future__ import annotations

import csv
import json
import statistics as st
import sys
from collections import defaultdict
from pathlib import Path

METER = 'chain-meter-v01'


def rows(path, key):
    with open(path, newline='', encoding='utf-8') as f:
        return {(r[key], r['leg']): r for r in csv.DictReader(f)}


def cell(d):
    run = json.loads((d / 'run.json').read_text(encoding='utf-8'))
    legs, ledger = rows(d / 'legs.csv', 'car'), rows(d / 'leg_ledger.csv', 'car')
    # A goal reached = a leg that started after the warm-up and arrived. NOT the runner's `counted` flag: that one
    # asks whether the leg could finish at 2.5x its free-flow time, and the free-flow time is computed from the
    # car's wished speed, which chain forming raises. With `counted` the chain arm showed +53% goals where the
    # count below shows +49% (seed 1): an artefact of the flag, not of the driving.
    warm = float(run['warmup_s'])
    good = {k: r for k, r in legs.items() if float(r['start_t']) >= warm and r['status'] == 'arrived'}
    counted = [r for r in legs.values() if float(r['start_t']) >= warm]
    m = run['layer_counts'].get(METER, {})
    open_s = max(m.get('open_car_s', 0), 1)
    everywhere = max(sum(m.get(f'{b}_car_s', 0) for b in ('open', 'mid', 'queue')), 1)
    lines = {n: m.get(f'open_line_{n}_car_s', 0) for n in range(2, 6)}
    drop = run['bottlenecks'].get('i10_eb_lane_drop', {})
    s = run['safety']
    return dict(
        run=run, good=good, ledger=ledger,
        goals=len(good), goals_hive=sum(r['kind'] == 'hivemind' for r in good.values()),
        time=st.mean(float(r['travel_s']) for r in good.values()) if good else float('nan'),
        missed=sum(int(r['missed_splits']) for r in counted),
        fuel=s['all'].get('l_per_100km'), fuel_hive=s['hivemind'].get('l_per_100km'),
        speed=s['all'].get('mean_speed_m_s'), km=s['all'].get('km'),
        hard45_hive=s['hivemind'].get('hard_brakes_4_5_per_1k'), hard45_regular=s['regular'].get('hard_brakes_4_5_per_1k'),
        brakers=s['all'].get('cars_hard_braking'),
        hard=s['all'].get('hard_brakes_3_per_1k'), hard_regular=s['regular'].get('hard_brakes_3_per_1k'),
        drop=drop.get('cars_per_hour'), drop_queued=drop.get('queued_share'),
        collisions=run.get('sumo_collisions_total'), teleports=run.get('sumo_teleports'),
        open_share=m.get('open_car_s', 0) / everywhere,
        open_linked=m.get('open_linked_car_s', 0) / open_s,
        open_le_1=m.get('open_gap_le_1.0', 0) / open_s,
        open_line=sum(n * v for n, v in lines.items()) / max(sum(lines.values()), 1),
        open_line_4=(lines[4] + lines[5]) / open_s,
        all_linked=sum(m.get(f'{b}_linked_car_s', 0) for b in ('open', 'mid', 'queue')) / everywhere,
        counts={k: v for name, c in run['layer_counts'].items() if name.startswith('sumo-chain') for k, v in c.items()})


def paired(a, b, who=None):
    keys = [k for k in a['good'] if k in b['good'] and (who is None or b['good'][k]['kind'] == who)]
    if not keys:
        return None, None, 0
    t = sum(float(a['good'][k]['travel_s']) for k in keys) / sum(float(b['good'][k]['travel_s']) for k in keys) - 1.

    def per_km(c):
        return sum(float(c['ledger'][k]['fuel_mg']) for k in keys) / max(sum(float(c['ledger'][k]['distance_m']) for k in keys), 1.)
    return 100. * t, 100. * (per_km(a) / per_km(b) - 1.), len(keys)


def main():
    root = Path(sys.argv[1])
    base = sys.argv[sys.argv.index('--base') + 1] if '--base' in sys.argv else 'off'
    cells = defaultdict(dict)
    for p in sorted(root.rglob('run.json')):
        c = cell(p.parent)
        cells[c['run']['seed']][c['run']['arm']] = c
    arms = [a for a in dict.fromkeys(a for s in cells.values() for a in s)]
    arms.sort(key=lambda a: (a != base, a))
    table = defaultdict(lambda: defaultdict(list))
    for seed, by in sorted(cells.items()):
        if base not in by:
            continue
        print(f'\n## seed {seed}\n')
        print('| arm | hivemind time on open road in a chain | ... in a line of 4+ | mean line | open road share of time | '
              'goals reached | vs base | km driven | matched trip time | hivemind | regular | matched fuel/km | fleet L/100km | lane-drop cars/h '
              '(queued) | missed exits | brakes over 4.5 m/s2 per 1k car-s: hivemind (regular) | cars that braked hard | collisions |')
        print('|' + ' --- |' * 18)
        for arm in arms:
            if arm not in by:
                continue
            c, b = by[arm], by[base]
            t, f, n = paired(c, b)
            th, _, _ = paired(c, b, 'hivemind')
            tr, _, _ = paired(c, b, 'regular')
            g = 100. * (c['goals'] / b['goals'] - 1.)
            vals = dict(linked=100 * c['open_linked'], line4=100 * c['open_line_4'], line=c['open_line'],
                        open=100 * c['open_share'], goals=c['goals'], goals_pct=g, time=t, time_h=th, time_r=tr, fuel=f,
                        l100=c['fuel'], drop=c['drop'], missed=c['missed'], hard45_hive=c['hard45_hive'], hard45_regular=c['hard45_regular'],
                        km_pct=100. * (c['km'] / b['km'] - 1.), brakers=c['brakers'],
                        collisions=c['collisions'], all_linked=100 * c['all_linked'])
            for k, v in vals.items():
                table[arm][k].append(v)
            print(f"| {arm} | {vals['linked']:.1f}% | {vals['line4']:.1f}% | {vals['line']:.1f} | {vals['open']:.0f}% | "
                  f"{c['goals']} | {g:+.1f}% | {100. * (c['km'] / b['km'] - 1.):+.1f}% | {t:+.1f}% | {th:+.1f}% | {tr:+.1f}% | {f:+.1f}% | {c['fuel']} | "
                  f"{c['drop']:.0f} ({c['drop_queued']}) | {c['missed']} | {c['hard45_hive']} ({c['hard45_regular']}) | {c['brakers']} | "
                  f"{c['collisions']} |")
            if c['counts']:
                print(f"|  | chain layer: {c['counts']} |")
    if len(cells) > 1:
        print(f'\n## mean of {len(cells)} seeds (min .. max)\n')
        for arm in arms:
            t = table[arm]
            print(f'- {arm}: ' + '; '.join(
                f'{k} {st.mean(v):.1f} ({min(v):.1f} .. {max(v):.1f})' for k, v in t.items() if all(x is not None for x in v)))


if __name__ == '__main__':
    main()
