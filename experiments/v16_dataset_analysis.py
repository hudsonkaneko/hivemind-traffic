"""Plan v16 study: analyze the dataset (experiments/v16_dataset.py) for specific places to improve. numpy only.

The user's request (November 28, 2026): "...then analyze the data for anything or any metrics that can be used to
infer places we can specifically improve at." Everything is read from the tables; nothing is simulated. Rows "never
tuned on" are expert v11's steps on development-d, held-out-3, held-out-4 and the study set (714 rows).

Writes analysis.json (every number the write-up quotes) next to the tables and prints a readable summary.
"""
import csv
import gzip
import json
import math
from collections import Counter, defaultdict
from pathlib import Path

import numpy as np

D = Path(__file__).resolve().parents[1] / 'outputs/highway-merge-v16/dataset'     # built by experiments/v16_dataset.py
FRESH = ('v16-development-d', 'v16-held-out-3', 'v16-held-out-4', 'v16-study')     # rows v11 was never tuned on
SHORT = {
    'v12-val-la-nb-pasadena-model-merge-8of16-medium': 'Pasadena merge 8/16',
    'v12-val-la-nb-pasadena-model-merge-focused-1of16-medium': 'Pasadena merge focused',
    'v05-validation-i110-merge': 'I-110 merge',
    'v12-val-la-sb-adams-model-passing-4of16-medium': 'Adams passing 4/16',
    'v05-val-0-cruise': 'cruise (v05)',
    'v05-val-0-passing': 'passing (v05)',
    'ramp-eval-train-2-lane-ramp120-ramp-started': 'ramp 120 m, 2 lanes',
    'ramp-eval-validation-2-lane-ramp180-ramp-started': 'ramp 180 m, 2 lanes',
    'ramp-eval-validation-4-lane-ramp180-ramp-started': 'ramp 180 m, 4 lanes',
    'v12-val-la-sb-adams-model-merge-focused-1of16-medium': 'Adams merge focused',
    'v12-val-la-sb-adams-model-merge-8of16-medium': 'Adams merge 8/16',
    'v05-validation-i110-following': 'I-110 following',
    'v02-development-60mph-cruise': 'cruise 60 mph',
    'v12-val-la-nb-pasadena-model-following-8of16-dense': 'Pasadena following 8/16',
}
OUT = {}


def rd(path):
    opener = gzip.open if str(path).endswith('.gz') else open
    with opener(path, 'rt', encoding='utf-8', newline='') as h:
        return list(csv.DictReader(h))


def f(x):
    return float(x) if x not in ('', None) else float('nan')


def wilson(k, n, z=1.96):
    if not n:
        return (float('nan'), float('nan'))
    p = k / n
    d = 1 + z * z / n
    c = (p + z * z / (2 * n)) / d
    h = z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return round(100 * (c - h), 1), round(100 * (c + h), 1)


def auc(score, y):
    """P(score of a failing car > score of a passing car), ties half (Mann-Whitney); NaN scores dropped."""
    s, y = np.asarray(score, float), np.asarray(y, int)
    keep = ~np.isnan(s)
    s, y = s[keep], y[keep]
    pos, neg = s[y == 1], s[y == 0]
    if not len(pos) or not len(neg):
        return float('nan'), int(keep.sum())
    order = np.argsort(np.concatenate([pos, neg]), kind='mergesort')
    ranks = np.empty(len(order))
    allv = np.concatenate([pos, neg])[order]
    i = 0
    while i < len(allv):                       # average ranks over ties
        j = i
        while j + 1 < len(allv) and allv[j + 1] == allv[i]:
            j += 1
        ranks[order[i:j + 1]] = (i + j) / 2 + 1
        i = j + 1
    r = ranks[:len(pos)].sum()
    return float((r - len(pos) * (len(pos) + 1) / 2) / (len(pos) * len(neg))), int(keep.sum())


def logistic(X, y, l2=1.0, iters=400):
    """L2 logistic regression by Newton steps; returns weights (bias first)."""
    X = np.hstack([np.ones((len(X), 1)), X])
    w = np.zeros(X.shape[1])
    reg = np.eye(X.shape[1]) * l2
    reg[0, 0] = 0
    for _ in range(iters):
        p = 1 / (1 + np.exp(-X @ w))
        g = X.T @ (p - y) + reg @ w
        H = X.T @ (X * (p * (1 - p))[:, None]) + reg
        step = np.linalg.solve(H, g)
        w -= step
        if np.abs(step).max() < 1e-8:
            break
    return w


def cv_auc(X, y, folds=5, seed=0, l2=1.0):
    rng = np.random.default_rng(seed)
    idx = rng.permutation(len(y))
    pred = np.zeros(len(y))
    for k in range(folds):
        test = idx[k::folds]
        train = np.setdiff1d(idx, test)
        mu, sd = X[train].mean(0), X[train].std(0) + 1e-9
        w = logistic((X[train] - mu) / sd, y[train], l2)
        pred[test] = np.hstack([np.ones((len(test), 1)), (X[test] - mu) / sd]) @ w
    return auc(pred, y)[0]


def tree(X, y, names, depth=3, min_leaf=8):
    """A small CART (Gini) printed as rules: [(rule, n, failing)]."""
    rules = []

    def gini(v):
        p = v.mean() if len(v) else 0
        return 2 * p * (1 - p)

    def grow(rows, path, d):
        yy = y[rows]
        if d == depth or len(rows) < 2 * min_leaf or yy.min() == yy.max():
            rules.append((' and '.join(path) or 'all', int(len(rows)), int(yy.sum())))
            return
        best = None
        for j in range(X.shape[1]):
            col = X[rows, j]
            ok = ~np.isnan(col)
            vals = np.unique(col[ok])
            for t in (vals[:-1] + vals[1:]) / 2 if len(vals) > 1 else []:
                left = rows[ok & (col <= t)]
                right = rows[~(ok & (col <= t))]
                if len(left) < min_leaf or len(right) < min_leaf:
                    continue
                score = (len(left) * gini(y[left]) + len(right) * gini(y[right])) / len(rows)
                if best is None or score < best[0]:
                    best = (score, j, t, left, right)
        if best is None or best[0] >= gini(yy) - 1e-9:
            rules.append((' and '.join(path) or 'all', int(len(rows)), int(yy.sum())))
            return
        _, j, t, left, right = best
        grow(left, path + [f'{names[j]} <= {t:.3g}'], d + 1)
        grow(right, path + [f'{names[j]} > {t:.3g} (or blank)'], d + 1)

    grow(np.arange(len(y)), [], 0)
    return rules


def section(title):
    print('\n' + '=' * 8, title)


# ------------------------------------------------------------------ tables
E = rd(D / 'episodes.csv')
M = rd(D / 'merge_cars.csv')
RC = rd(D / 'route_cars.csv')
v11 = [e for e in E if e['driver_version'] == '11' and e['row_set'] in FRESH]
v11m = [m for m in M if m['driver_version'] == '11' and m['row_set'] in FRESH]
v11r = [r for r in RC if r['driver_version'] == '11' and r['row_set'] in FRESH]

# ------------------------------------------------------------------ 1. where the failures are
section('1. v11 on rows it was never tuned on')
n, k = len(v11), sum(int(e['rebaselined_pass']) for e in v11)
OUT['v11_fresh'] = dict(rows=n, passed=k, pct=round(100 * k / n, 1), wilson=wilson(k, n),
                        by_step={s: [sum(int(e['rebaselined_pass']) for e in v11 if e['step'] == s),
                                     sum(1 for e in v11 if e['step'] == s)] for s in sorted({e['step'] for e in v11})})
print(OUT['v11_fresh'])
cases = []
for case in SHORT:
    rows = [e for e in v11 if e['case'] == case]
    p = sum(int(e['rebaselined_pass']) for e in rows)
    kinds = Counter(kk[5:] for e in rows if e['rebaselined_pass'] == '0' for kk in e
                    if kk.startswith('fail_') and kk != 'fail_other' and e[kk] == '1')
    cases.append(dict(case=SHORT[case], passed=p, rows=len(rows), pct=round(100 * p / len(rows), 1),
                      wilson=wilson(p, len(rows)), failed=len(rows) - p, kinds=dict(kinds)))
cases.sort(key=lambda c: c['pct'])
OUT['cases'] = cases
for c in cases:
    print(f"  {c['passed']:3d}/{c['rows']}  {c['pct']:5.1f}%  {c['wilson']}  {c['case']}  {c['kinds']}")
worst4 = [c['case'] for c in cases[:4]]
lost4 = sum(c['failed'] for c in cases[:4])
OUT['worst4'] = dict(cases=worst4, failed=lost4, of=n - k,
                     pct_if_half_fixed=round(100 * (k + lost4 / 2) / n, 1))
print('  worst four cases hold', lost4, 'of', n - k, 'failures; fixing half of them gives',
      OUT['worst4']['pct_if_half_fixed'], '%')

# driver learning curve on shared development rows
section('1b. every driver on the same development rows (v15-development, 70 rows)')
curve = {}
for e in E:
    if e['row_set'] == 'v15-development':
        c = curve.setdefault(e['driver_version'], defaultdict(lambda: [0, 0]))
        c[SHORT[e['case']]][0] += int(e['rebaselined_pass'])
        c[SHORT[e['case']]][1] += 1
OUT['dev_curve'] = {v: {cs: f'{a}/{b}' for cs, (a, b) in sorted(c.items())} for v, c in sorted(curve.items(), key=lambda x: int(x[0]))}
for v, c in OUT['dev_curve'].items():
    tot = [sum(int(x.split('/')[i]) for x in c.values()) for i in (0, 1)]
    print(f'  v{v}: {tot[0]}/{tot[1]}', {cs: x for cs, x in c.items() if x.split('/')[0] != x.split('/')[1]})

# ------------------------------------------------------------------ 2. merge-car failure taxonomy
section('2. graded merging cars (v11, never-tuned rows): why they fail')
tax = defaultdict(Counter)
for m in v11m:
    road = SHORT[m['case']]
    tax[road]['cars'] += 1
    if m['qualified'] == '1':
        continue
    tax[road]['failing'] += 1
    if m['fail_band'] == '1':
        slow = int(m['n_below']) >= int(m['n_above'])
        before = int(m['misses_before_merge']) * 2 >= int(m['n_below']) + int(m['n_above'])
        tax[road][f"band_{'too_slow' if slow else 'too_fast'}_{'before' if before else 'after'}_merge"] += 1
    for kk in ('fail_neighbor_brake', 'fail_stop', 'fail_approach_stop', 'fail_jerk', 'fail_override', 'fail_coverage'):
        if m[kk] == '1':
            tax[road][kk[5:]] += 1
OUT['merge_taxonomy'] = {r: dict(c) for r, c in tax.items()}
for r, c in tax.items():
    print(f'  {r}: {dict(c)}')

# ------------------------------------------------------------------ 3. per-feature AUC + a small model
section('3. which pre-merge features separate failing merging cars (v11, never-tuned rows)')
FEATS = ['start_speed', 'start_allowed_speed', 'controlled_count', 'pre_entry_min_speed', 'pre_entry_mean_speed',
         'pre_entry_below_1_s', 'pre_entry_below_1_longest_s', 'speed_at_entry', 'entry_time_s',
         'exp_hold_s', 'exp_run_up_s', 'exp_hold_longest_s', 'exp_hold_speed_mean', 'exp_hold_speed_min',
         'exp_hold_crawl_s', 'exp_commit_flips', 'exp_uncommits', 'exp_first_commit_t', 'exp_go_s_at_commit',
         'exp_arrive_s_at_commit', 'exp_entry_m_s_at_commit', 'exp_first_arrive_s', 'exp_first_go_s',
         'exp_stop_need_max', 'exp_dilemma_s', 'exp_waited_for_n', 'exp_lane_end_stop_n', 'exp_safety_n',
         'exp_projected_gap_min', 'exp_request_min', 'window_start_speed']
y = np.array([1 - int(m['qualified']) for m in v11m])
X = np.array([[f(m[c]) for c in FEATS] for m in v11m])
ranked = []
for j, c in enumerate(FEATS):
    a, used = auc(X[:, j], y)
    if not math.isnan(a):
        fail_med = float(np.nanmedian(X[y == 1, j])) if np.any(~np.isnan(X[y == 1, j])) else float('nan')
        pass_med = float(np.nanmedian(X[y == 0, j])) if np.any(~np.isnan(X[y == 0, j])) else float('nan')
        ranked.append(dict(feature=c, auc=round(a, 3), strength=round(abs(a - .5) * 2, 3), cars=used,
                           failing_median=round(fail_med, 2), passing_median=round(pass_med, 2)))
ranked.sort(key=lambda r: -r['strength'])
OUT['feature_auc'] = ranked
for r in ranked[:14]:
    print(f"  AUC {r['auc']:.3f}  {r['feature']:28s} failing median {r['failing_median']:8.2f}  passing {r['passing_median']:8.2f}  (n {r['cars']})")
# model with missing -> 0 plus a missing flag for the junction features
Xm = np.nan_to_num(X, nan=0.)
roads = sorted({m['road'] for m in v11m})
Xr = np.array([[1. if m['road'] == r else 0. for r in roads] for m in v11m])
OUT['model'] = dict(cars=int(len(y)), failing=int(y.sum()),
                    cv_auc_features=round(cv_auc(Xm, y), 3),
                    cv_auc_road_only=round(cv_auc(Xr, y), 3),
                    cv_auc_both=round(cv_auc(np.hstack([Xm, Xr]), y), 3))
print('  5-fold logistic AUC: road only', OUT['model']['cv_auc_road_only'], '| features',
      OUT['model']['cv_auc_features'], '| both', OUT['model']['cv_auc_both'])
rules = tree(X, y, FEATS, depth=3, min_leaf=8)
OUT['tree'] = [dict(rule=r, cars=nn, failing=ff) for r, nn, ff in rules]
for r, nn, ff in rules:
    print(f'  tree: {ff:3d}/{nn:3d} fail  {r}')

# ------------------------------------------------------------------ 4. time-series: where in the window misses happen
section('4. decision level: where the band misses happen (v11, never-tuned rows)')
fresh_steps = {e['step'] for e in v11}
qual = {(m['step'], m['row'], m['agent']): m for m in v11m}
bins = defaultdict(lambda: defaultdict(lambda: [0, 0]))            # group -> rel second -> [misses, samples]
wait = defaultdict(lambda: dict(wait_samples=0, wait_misses=0, band_lo=[], speed=[], last_wait=None, misses=0))
lanes = defaultdict(list)                                          # I-110 cars: (t, lane, neighbour acceleration)
for r in rd(D / 'decisions.csv.gz'):
    key = (r['step'], r['row'], r['agent'])
    if r['step'] not in fresh_steps or key not in qual:
        continue
    m = qual[key]
    if r['in_window'] == '1' and r['speed_match_rebaselined'] != '' and r['eligible'] == '1':
        g = SHORT[m['case']] + (' failing' if m['qualified'] == '0' else ' passing')
        b = int(math.floor(f(r['rel_merge_s'])))
        miss = r['speed_match_rebaselined'] == '0'
        bins[g][b][0] += miss
        bins[g][b][1] += 1
        w = wait[key]
        w['misses'] += miss
        if r['exp_wait_phase']:
            w['wait_samples'] += 1
            w['wait_misses'] += miss
            if r['band_lo']:
                w['band_lo'].append(f(r['band_lo']))
                w['speed'].append(f(r['speed']))
    if r['exp_wait_phase']:
        wait[key]['last_wait'] = f(r['t'])
    if m['road'] == 'i110':
        lanes[key].append((f(r['t']), r['lane'], f(r['neighbor_acc']) if r['in_window'] == '1' else float('nan')))
OUT['miss_profile'] = {g: {b: round(v[0] / v[1], 2) for b, v in sorted(d.items()) if v[1] >= 10}
                       for g, d in sorted(bins.items()) if 'failing' in g}
for g, prof in OUT['miss_profile'].items():
    print(f'  {g}: miss rate by second from merge completion', prof)

# ------------------------------------------------------------------ 5. Pasadena yield holds
section('5. yield-line waits (Pasadena merges): what decides pass or fail')
pas = [m for m in v11m if m['road'] == 'la_pasadena_nb' and m['scenario'] == 'merge']
rows5 = []
for m in pas:
    key = (m['step'], m['row'], m['agent'])
    w = wait[key]
    lead = (f(m['merge_completed_t']) - w['last_wait']) if w['last_wait'] is not None and m['merge_completed_t'] else float('nan')
    gapv = (np.mean(np.array(w['band_lo']) - np.array(w['speed']))) if w['band_lo'] else float('nan')
    allowed = int(m['samples']) - math.ceil(.9 * int(m['counted_samples']))
    rows5.append(dict(key=key, fail=1 - int(m['qualified']), lead=lead, wait_in_window=w['wait_samples'],
                      wait_misses=w['wait_misses'], misses=w['misses'], band_over_speed=gapv,
                      allowed=max(0, int(m['counted_samples']) - math.ceil(.9 * int(m['counted_samples']))),
                      pass_without_wait_misses=int(w['misses'] - w['wait_misses'] <= int(m['counted_samples']) - math.ceil(.9 * int(m['counted_samples'])))))
fails = [r for r in rows5 if r['fail']]
OUT['pasadena'] = dict(
    cars=len(rows5), failing=len(fails),
    failing_with_waiting_misses=sum(1 for r in fails if r['wait_misses'] > 0),
    failing_that_pass_without_waiting_misses=sum(r['pass_without_wait_misses'] for r in fails),
    share_of_failing_misses_while_waiting=round(sum(r['wait_misses'] for r in fails) / max(1, sum(r['misses'] for r in fails)), 3),
    waited_in_window=sum(1 for r in rows5 if r['wait_in_window'] > 0),
    waited_in_window_failing=sum(1 for r in rows5 if r['wait_in_window'] > 0 and r['fail']),
    no_wait_in_window_failing=sum(1 for r in rows5 if r['wait_in_window'] == 0 and r['fail']),
    no_wait_in_window=sum(1 for r in rows5 if r['wait_in_window'] == 0))
# the decisive variable: how far the band's lower edge is above the waiting car
for thr in (2., 4., 6.):
    hi = [r for r in rows5 if r['wait_in_window'] > 0 and r['band_over_speed'] > thr]
    lo = [r for r in rows5 if r['wait_in_window'] > 0 and not r['band_over_speed'] > thr]
    OUT['pasadena'][f'band_above_waiting_car_by_{thr:g}'] = dict(above=[sum(r['fail'] for r in hi), len(hi)],
                                                                 not_above=[sum(r['fail'] for r in lo), len(lo)])
OUT['pasadena']['lead_auc'] = round(auc([-r['lead'] for r in rows5], [r['fail'] for r in rows5])[0], 3)
OUT['pasadena']['band_over_speed_auc'] = round(auc([r['band_over_speed'] for r in rows5], [r['fail'] for r in rows5])[0], 3)
print(OUT['pasadena'])

# ------------------------------------------------------------------ 6. I-110 merges
section('6. I-110 merge: neighbour braking and slow entries')
i110 = [m for m in v11m if m['road'] == 'i110' and m['scenario'] == 'merge']
nbf = [m for m in i110 if m['fail_neighbor_brake'] == '1']
OUT['i110'] = dict(
    cars=len(i110), failing=sum(m['qualified'] == '0' for m in i110), neighbor_brake=len(nbf),
    neighbor_brake_time_rel_merge=sorted(round(f(m['neighbor_min_rel_merge_s']), 1) for m in nbf),
    neighbor_brake_values=sorted(round(f(m['neighbor_min']), 2) for m in nbf),
    neighbor_brake_rows_with_cut_in=sum(1 for m in nbf if any(e['step'] == m['step'] and e['row'] == m['row']
                                                              and int(e['events_cut_ins']) > 0 for e in v11)),
    entry_speed_failing_median=round(float(np.nanmedian([f(m['speed_at_entry']) for m in i110 if m['qualified'] == '0'])), 2),
    entry_speed_passing_median=round(float(np.nanmedian([f(m['speed_at_entry']) for m in i110 if m['qualified'] == '1'])), 2),
    band_slow=sum(1 for m in i110 if m['fail_band'] == '1'),
    band_slow_after_merge=sum(1 for m in i110 if m['fail_band'] == '1' and int(m['misses_before_merge']) * 2 < int(m['n_below']) + int(m['n_above'])))


def lane_changes(seq):
    """Times the car moves to another lane index of the same edge (junction lanes skipped)."""
    out = []
    for (_, la, _), (tb, lb, _) in zip(seq, seq[1:]):
        if la and lb and not la.startswith(':') and not lb.startswith(':'):
            (ea, ia), (eb, ib) = la.rsplit('_', 1), lb.rsplit('_', 1)
            if ea == eb and ia != ib:
                out.append(tb)
    return out


timing, background = [], set()
for m in nbf:
    key = (m['step'], m['row'], m['agent'])
    seq = lanes[key]
    t_min, a_min = min(((t, a) for t, _, a in seq if not math.isnan(a)), key=lambda x: x[1])
    changes = lane_changes(seq)
    rel = [round(t_min - t, 1) for t in changes]
    at_change = any(-.5 <= x <= 2. for x in rel)        # from 0.5 s before to 2 s after our own lane change
    timing.append(dict(car=key, neighbor_min=round(a_min, 2), after_own_lane_change_s=rel, near_own_lane_change=at_change))
    if not at_change:
        background.add(key)
OUT['i110']['brake_vs_own_lane_change'] = timing
OUT['i110']['near_own_lane_change'] = sum(t['near_own_lane_change'] for t in timing)
print(OUT['i110'])

# ------------------------------------------------------------------ 7. passing and route checks
section('7. passing gate and per-car route checks')
pe = [e for e in v11 if e['task'] == 'passing']
OUT['passing'] = dict(rows=len(pe), zero_passes=sum(1 for e in pe if e['passes'] in ('0', '')),
                      by_case={SHORT[c]: [sum(1 for e in pe if e['case'] == c and e['passes'] in ('0', '')),
                                          sum(1 for e in pe if e['case'] == c)] for c in sorted({e['case'] for e in pe})},
                      zero_pass_lane_changes=dict(Counter(e['lane_changes'] for e in pe if e['passes'] in ('0', ''))),
                      passing_lane_changes=dict(Counter(e['lane_changes'] for e in pe if e['passes'] not in ('0', ''))))
print(OUT['passing'])
checks = Counter()
for r in v11r:
    for kk in r:
        if kk.startswith('check_') and r[kk] == '0':
            checks[(SHORT[r['case']], kk[6:])] += 1
OUT['route_checks'] = {f'{a} | {b}': v for (a, b), v in checks.most_common()}
print(OUT['route_checks'])
jerk_rows = [e for e in v11 if e['fail_raw_request_jerk'] == '1']
OUT['raw_jerk_rows'] = [(e['step'], e['row'], SHORT[e['case']], e['n_failures']) for e in jerk_rows]
print('raw request jerk rows', OUT['raw_jerk_rows'])

# ------------------------------------------------------------------ 8. what each target is worth in rows
section('8. rows each target would recover (an upper bound: assumes the fix changes nothing else)')
other_kinds = ('fail_stop', 'fail_approach_stop', 'fail_jerk', 'fail_override', 'fail_coverage')
by_row = defaultdict(list)
for m in v11m:
    if m['qualified'] == '0':
        by_row[(m['step'], m['row'])].append(m)


def wait_fixed(m):
    w = wait[(m['step'], m['row'], m['agent'])]
    c = int(m['counted_samples'])
    return (m['road'] == 'la_pasadena_nb' and w['misses'] - w['wait_misses'] <= c - math.ceil(.9 * c)
            and m['fail_neighbor_brake'] == '0' and not any(m[x] == '1' for x in other_kinds))


def brake_unattributed(m):
    return ((m['step'], m['row'], m['agent']) in background and m['fail_band'] == '0'
            and not any(m[x] == '1' for x in other_kinds))


def flips(fixed, steps=None):
    count = 0
    for e in v11:
        if e['rebaselined_pass'] == '1' or (steps and e['step'] not in steps):
            continue
        kinds = [kk for kk in e if kk.startswith('fail_') and kk != 'fail_other' and e[kk] == '1']
        if kinds == ['fail_rolling_merge_quality'] and all(fixed(m) for m in by_row[(e['step'], e['row'])]):
            count += 1
    return count


OUT['what_if'] = dict(
    pasadena_waits=flips(wait_fixed), unattributed_neighbour_brakes=flips(brake_unattributed),
    both=flips(lambda m: wait_fixed(m) or brake_unattributed(m)),
    held_out_4_pasadena_waits=flips(wait_fixed, {'held-out-4'}))
for kk in ('pasadena_waits', 'both'):
    OUT['what_if'][kk + '_pct'] = round(100 * (k + OUT['what_if'][kk]) / n, 1)
print(OUT['what_if'])

# ------------------------------------------------------------------ 9. the environment's gap plan during waits
section("9. yield waits: the environment's gap plan (which sets the gate's road target) while the car waits")
ramp_roads = ('la_pasadena_nb', 'la_adams_sb')
plan_kinds = {'0': Counter(), '1': Counter()}
graded = defaultdict(list)                     # car -> [(match, waiting, plan rear kind)] over counted window samples
for r in rd(D / 'decisions.csv.gz'):
    key = (r['step'], r['row'], r['agent'])
    if r['step'] not in fresh_steps or key not in qual or qual[key]['road'] not in ramp_roads:
        continue
    if r['in_window'] == '1' and r['eligible'] == '1' and r['speed_match_rebaselined'] != '':
        graded[key].append((r['speed_match_rebaselined'] == '1', bool(r['exp_wait_phase']), r['env_gap_rear']))
        if r['exp_wait_phase'] and qual[key]['road'] == 'la_pasadena_nb':
            plan_kinds[qual[key]['qualified']][f"{r['env_gap_slot']}/{r['env_gap_rear']}"] += 1
OUT['env_gap_plan_while_waiting'] = {('failing' if q == '0' else 'passing'): dict(c.most_common()) for q, c in plan_kinds.items()}
print(OUT['env_gap_plan_while_waiting'])
# what-if: the gate does not count waiting samples whose plan takes a car queued behind us on our own ramp as the
# gap's rear. 'ramp' rears are ramp-flow cars 4-15 m behind at 1-2 m/s; 'agent' rears during these waits were all on our
# own ramp lane (checked in the traces, not in this table), so the second variant drops both.
def what_if(kinds):
  flipped_cars, changed = set(), []
  for key, rows9 in graded.items():
    m = qual[key]
    kept = [ok for ok, waiting, rear in rows9 if not (waiting and rear in kinds)]
    new_ok = (bool(kept) and sum(kept) / len(kept) >= .9 and len(kept) * 2 >= int(m['samples'])
              and not any(m[x] == '1' for x in other_kinds + ('fail_neighbor_brake',)))
    if new_ok != (m['qualified'] == '1'):
        changed.append(dict(car=key, before=float(m['speed_match']), after=round(sum(kept) / max(1, len(kept)), 3),
                            dropped=len(rows9) - len(kept), now_passes=new_ok))
    if new_ok and m['qualified'] == '0':
        flipped_cars.add(key)
  res = dict(cars_changed=len(changed), passing_cars_now_failing=sum(1 for c in changed if not c['now_passes']),
             rows=flips(lambda m: (m['step'], m['row'], m['agent']) in flipped_cars),
             held_out_4=flips(lambda m: (m['step'], m['row'], m['agent']) in flipped_cars, {'held-out-4'}), cars=changed)
  res['pct'] = round(100 * (k + res['rows']) / n, 1)
  print(kinds, {kk: v for kk, v in res.items() if kk != 'cars'})
  return res
OUT['what_if_ramp_rear'] = what_if(('ramp',))
OUT['what_if_own_ramp_rear'] = what_if(('ramp', 'agent'))

(D / 'analysis.json').write_text(json.dumps(OUT, indent=1, default=str), encoding='utf-8')
print('\nwrote', D / 'analysis.json')
