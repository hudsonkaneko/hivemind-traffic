import pickle, json, sys, collections, statistics as st
from pathlib import Path
import numpy as np
import os; B = Path(os.environ.get('SG', '/home/user/integ/outputs/speedgap'))
MPH = 2.23694
def load(name):
    rows = pickle.load(open(B/name/'rows.pkl', 'rb'))
    return rows
def slots_of(name):
    tr = json.loads((B/name/'cell'/'treated.json').read_text())
    tr = sorted(tr, key=lambda s: int(s.rsplit('_',1)[1]))
    m = {f'agent_{i}': s for i, s in enumerate(tr)}
    return m, set(tr)
def slot(car, amap):
    return amap[car] if car.startswith('agent_') else 'sandbox_' + car.split('_')[1]

def summarize(name, ref_rows=None, treated_slots=None, t0=0., t1=1e9):
    rows = [r for r in load(name) if t0 <= r[0] < t1]
    amap, tset = slots_of(name) if name != 'p0' else ({}, treated_slots)
    if name == 'p0':
        rows = [(r[0], r[1], ('sandbox_'+r[1].split('_')[1]) in tset) + tuple(r[3:]) for r in rows]
    out = {}
    H = [r for r in rows if r[2]]; R = [r for r in rows if not r[2]]
    out['raw_mph'] = (np.mean([r[5] for r in H])*MPH if H else None, np.mean([r[5] for r in R])*MPH)
    out['limit_mph'] = (np.mean([r[7] for r in H])*MPH if H else None, np.mean([r[7] for r in R])*MPH)
    # matched: per (edge, 10 s bin) mean of each class, weighted by hivemind samples
    cell = collections.defaultdict(lambda: ([], []))
    for r in rows:
        cell[(r[3], int(r[0]//10))][0 if r[2] else 1].append(r[5])
    d, w, hm, rm = [], [], [], []
    for k, (h, g) in cell.items():
        if h and g:
            d.append(np.mean(h)-np.mean(g)); w.append(len(h)); hm.append(np.mean(h)); rm.append(np.mean(g))
    if w:
        out['matched_edge_time_mph'] = (np.average(hm, weights=w)*MPH, np.average(rm, weights=w)*MPH, np.average(d, weights=w)*MPH, sum(w)/max(len(H),1))
    # per lane too
    cell = collections.defaultdict(lambda: ([], []))
    for r in rows:
        cell[(r[4], int(r[0]//10))][0 if r[2] else 1].append(r[5])
    hm, rm, w = [], [], []
    for k, (h, g) in cell.items():
        if h and g:
            w.append(len(h)); hm.append(np.mean(h)); rm.append(np.mean(g))
    if w: out['matched_lane_time_mph'] = (np.average(hm, weights=w)*MPH, np.average(rm, weights=w)*MPH)
    # speed relative to the car's own allowed speed
    out['speed_over_allowed'] = (np.mean([r[5]/r[7] for r in H if r[7]>0]) if H else None, np.mean([r[5]/r[7] for r in R if r[7]>0]))
    # time headway when following within 150 m and moving > 5 m/s
    def th(S):
        v = [r[10]/r[5] for r in S if r[10] is not None and r[5] > 5]
        return (np.median(v), np.percentile(v, 25)) if v else None
    out['headway_s_median_p25'] = (th(H), th(R))
    # free road: no leader within 150 m, moving: how fast vs allowed
    def free(S):
        v = [r[5]/r[7] for r in S if r[10] is None and r[7] > 0]
        return (np.mean(v), len(v)/max(len(S),1)) if v else None
    out['free_speed_ratio_and_share'] = (free(H), free(R))
    # same slots: treated slots' speed here vs in p0
    if ref_rows is not None:
        def by_slot(rs, am, sset):
            acc = collections.defaultdict(list)
            for r in rs:
                s = slot(r[1], am)
                if s in sset: acc[s].append(r[5])
            return acc
        here = by_slot(rows, amap, tset); there = by_slot([r for r in ref_rows if t0 <= r[0] < t1], {}, tset)
        common = [s for s in here if s in there]
        out['same_slots_here_vs_p0_mph'] = (np.mean([np.mean(here[s]) for s in common])*MPH, np.mean([np.mean(there[s]) for s in common])*MPH, len(common))
        rest = {slot(r[1], amap) for r in rows} - tset
        hr = by_slot(rows, amap, rest); tr_ = by_slot([r for r in ref_rows if t0 <= r[0] < t1], {}, rest)
        c2 = [s for s in hr if s in tr_]
        out['other_slots_here_vs_p0_mph'] = (np.mean([np.mean(hr[s]) for s in c2])*MPH, np.mean([np.mean(tr_[s]) for s in c2])*MPH, len(c2))
    # lane changes per car-minute (lane index change on same edge between samples)
    last, lc = {}, [0, 0]; n = [set(), set()]
    for r in sorted(rows, key=lambda r: (r[1], r[0])):
        k = 0 if r[2] else 1; n[k].add(r[1])
        p = last.get(r[1])
        if p and p[0] == r[3] and p[1] != r[4]: lc[k] += 1
        last[r[1]] = (r[3], r[4])
    mins = (t1 if t1 < 1e8 else 180) - t0
    out['lane_changes_per_car_min'] = (lc[0]/max(len(n[0]),1)/(mins/60), lc[1]/max(len(n[1]),1)/(mins/60))
    return out

if __name__ == '__main__':
    names = sys.argv[1:]
    p0 = load('p0')
    for t0, t1 in ((0, 1e9), (0, 90), (90, 1e9)):
        print(f'==== window {t0}-{t1}')
        for nm in names:
            _, ts = slots_of(nm)
            o = summarize(nm, ref_rows=p0, t0=t0, t1=t1)
            print(nm); [print('  ', k, v) for k, v in o.items()]
        if names:
            o = summarize('p0', treated_slots=ts, t0=t0, t1=t1); print('p0 (treated slots marked as if hivemind)'); [print('  ', k, v) for k, v in o.items()]

def fuel(name, tset=None, t0=60.):
    """L/100 km and mean speed for hivemind vs regular (or for tset slots in p0), samples from t0 on."""
    rows = [r for r in load(name) if r[0] >= t0 and len(r) > 14]
    if name == 'p0':
        rows = [(r[0], r[1], ('sandbox_'+r[1].split('_')[1]) in tset) + tuple(r[3:]) for r in rows]
    out = {}
    for lab, X in (('hive', [r for r in rows if r[2]]), ('rest', [r for r in rows if not r[2]])):
        if not X: continue
        mg = sum(r[14] for r in X) * .5; m = sum(r[5] for r in X) * .5
        work = sum(max(0., r[12]) * r[5] for r in X) * .5   # positive accel work per mass, m2/s2... per km below
        out[lab] = dict(L_per_100km=round(mg / 745. / 1000. / (m / 1e5), 2), mph=round(m / (.5 * len(X)) * MPH, 1),
                        pos_accel_work_per_km=round(work / (m / 1000.), 1))
    return out
