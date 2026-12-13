import csv, json, sys, statistics as st
from pathlib import Path
root = Path(sys.argv[1])
DROP = 'w1035902840'
def legs(d):
    out = {}
    for r in csv.DictReader(open(d/'legs.csv')):
        out[(r['car'], r['leg'])] = r
    return out
def led(d):
    return {(r['car'], r['leg']): r for r in csv.DictReader(open(d/'leg_ledger.csv'))}
for seed in sorted(root.glob('n1000/seed-*')) or sorted(root.glob('**/seed-*')):
    cell = seed/'p080'
    base = cell/'av-off'
    if not (base/'run.json').exists(): continue
    bl, bled = legs(base), led(base)
    brun = json.load(open(base/'run.json'))
    print('==', seed.name)
    for arm in ('av-off', 'av-solo', 'av-split'):
        d = cell/arm
        if not (d/'run.json').exists(): print(arm, 'not finished'); continue
        run = json.load(open(d/'run.json')); al, aled = legs(d), led(d)
        def ok(r): return r['status'] == 'arrived' and r['counted'] == '1'
        both = [k for k in bl if k in al and ok(bl[k]) and ok(al[k])]
        def cmp(keys, who=None):
            keys = [k for k in keys if who is None or bl[k]['kind'] == who]
            if not keys: return 'n=0'
            b = sum(float(bl[k]['travel_s']) for k in keys)/len(keys); a = sum(float(al[k]['travel_s']) for k in keys)/len(keys)
            fb = sum(float(bled[k]['fuel_mg']) for k in keys)/max(sum(float(bled[k]['distance_m']) for k in keys),1)
            fa = sum(float(aled[k]['fuel_mg']) for k in keys)/max(sum(float(aled[k]['distance_m']) for k in keys),1)
            return f'n={len(keys)} time {b:.1f}->{a:.1f} s ({100*(a/b-1):+.1f}%) fuel/km {100*(fa/fb-1):+.1f}%'
        drop = [k for k in both if DROP in bl[k]['route'].split()]
        rest = [k for k in both if DROP not in bl[k]['route'].split()]
        counted = [r for r in al.values() if r['counted'] == '1']
        arrived = [r for r in counted if r['status'] == 'arrived']
        ms = sum(int(r['missed_splits']) for r in counted)
        fl = run['bottlenecks']
        print(f"{arm:8s} legs arrived {len(arrived)} (counted {len(counted)}), mean time {st.mean(float(r['travel_s']) for r in arrived):.1f}, missed splits {ms}, collisions {run.get('sumo_collisions_total')}, teleports {run.get('sumo_teleports')}")
        print('   flow/h:', {k: (round(v['cars_per_hour']), v['queued_share']) for k, v in fl.items()})
        print('   fleet L/100km all', run['safety']['all'].get('l_per_100km'), 'speed', run['safety']['all'].get('mean_speed_m_s'))
        if arm != 'av-off':
            print('   matched all   :', cmp(both), '| hivemind', cmp(both, 'hivemind'), '| regular', cmp(both, 'regular'))
            print('   via lane drop :', cmp(drop))
            print('   other legs    :', cmp(rest))
            lc = run['layer_counts']; 
            for name, c in lc.items():
                if 'reroute' in name: print('   layer', {k: v for k, v in sorted(c.items(), key=lambda x: -x[1])[:9]})
