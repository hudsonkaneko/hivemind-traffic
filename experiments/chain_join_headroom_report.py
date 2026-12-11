"""Summarise chain_join_headroom.py runs: how often a forced alternative beats the rule beyond the noise.

For each decision car and alternative, the change against the rule's own rollout from the same restored state:
chain car-seconds nearby (more is better), regular cars' hard-braking onsets nearby (fewer is better) and regular
cars' distance nearby (more is better). Noise: the 90th percentile of the `null` alternative's absolute change, per
measure. One score, with weights stated here (a choice, not a standard): score = chain_s - 10 x hard brakes
+ 50 x regular km. An alternative "beats" the rule when its score gain exceeds the null's 90th percentile score
change; "Pareto-better" when it is better beyond noise on one side (chains, or regular traffic) and not worse beyond
noise on the other. Decisions whose rule rollout had a collision nearby (a restore artefact) are left out.

    python experiments/chain_join_headroom_report.py outputs/chain-formation/headroom/s30-seed1 ... --out report.md
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path

W_HARD, W_KM = 10., 50.


def score(o):
    return o['chain_s'] - W_HARD * o['reg_hard'] + W_KM * o['reg_km']


def pct(xs, q):
    xs = sorted(xs)
    return xs[min(len(xs) - 1, int(q * len(xs)))] if xs else 0.


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('runs', nargs='+')
    ap.add_argument('--out', required=True)
    a = ap.parse_args()
    recs = []
    for r in a.runs:
        f = Path(r) / 'records.json'
        if f.exists():
            for rec in json.loads(f.read_text()):
                rec['run'] = Path(r).name
                recs.append(rec)
    kept = [r for r in recs if 'rule' in r['outcomes'] and r['outcomes']['rule']['collided'] == 0]
    dropped = len(recs) - len(kept)

    def delta(r, alt):
        o, b = r['outcomes'][alt], r['outcomes']['rule']
        return dict(chain=o['chain_s'] - b['chain_s'], own=o['own_chain_s'] - b['own_chain_s'],
                    hard=o['reg_hard'] - b['reg_hard'], km=o['reg_km'] - b['reg_km'], score=score(o) - score(b))
    nulls = [delta(r, 'null') for r in kept if 'null' in r['outcomes']]
    noise = {k: pct([abs(d[k]) for d in nulls], .9) for k in ('chain', 'hard', 'km', 'score')}
    rows, summary = [], {}
    alts = sorted({alt for r in kept for alt in r['outcomes']} - {'rule'})
    for kind in ('looking', 'approaching'):
        for alt in alts:
            ds = [delta(r, alt) for r in kept if r['kind'] == kind and alt in r['outcomes']]
            if not ds:
                continue
            beats = sum(d['score'] > noise['score'] for d in ds)
            worse = sum(d['score'] < -noise['score'] for d in ds)
            chain_up = lambda d: d['chain'] > noise['chain']
            reg_ok = lambda d: d['hard'] <= noise['hard'] and d['km'] >= -noise['km']
            reg_up = lambda d: d['hard'] < -noise['hard'] or d['km'] > noise['km']
            chain_ok = lambda d: d['chain'] >= -noise['chain']
            pareto = sum((chain_up(d) and reg_ok(d)) or (reg_up(d) and chain_ok(d)) for d in ds)
            mean = {k: round(sum(d[k] for d in ds) / len(ds), 3) for k in ('chain', 'own', 'hard', 'km', 'score')}
            summary[f'{kind}:{alt}'] = dict(n=len(ds), beats=beats, worse=worse, pareto_better=pareto, mean=mean)
            rows.append(f"| {kind} | {alt} | {len(ds)} | {beats} ({100 * beats / len(ds):.0f}%) "
                        f"| {worse} ({100 * worse / len(ds):.0f}%) | {pareto} | {mean['chain']:+.1f} "
                        f"| {mean['own']:+.1f} | {mean['hard']:+.2f} | {mean['km']:+.3f} | {mean['score']:+.1f} |")
    forced = [(r, alt) for r in kept for alt in r['outcomes'] if alt not in ('rule', 'null')]
    total_beats = sum(delta(r, alt)['score'] > noise['score'] for r, alt in forced)
    decisions_with_better = sum(any(delta(r, alt)['score'] > noise['score'] for alt in r['outcomes']
                                    if alt not in ('rule', 'null')) for r in kept)
    lines = [
        f'Decisions: {len(kept)} kept ({dropped} left out: a collision near the car in the rule rollout), '
        f'from {len(set(r["run"] for r in kept))} runs.',
        f'Noise (90th percentile of |null - rule|): chain {noise["chain"]:.1f} car-s, hard brakes '
        f'{noise["hard"]:.1f}, regular distance {noise["km"]:.3f} km, score {noise["score"]:.1f}.',
        f'Forced alternatives beating the rule beyond noise: {total_beats} of {len(forced)} '
        f'({100 * total_beats / max(1, len(forced)):.0f}%). Decisions where at least one alternative beats it: '
        f'{decisions_with_better} of {len(kept)}.',
        '',
        '| Decision | Alternative | n | Beats rule | Worse than rule | Pareto-better | Mean change in chain car-s '
        '| Own chain s | Regular hard brakes | Regular km | Score |',
        '|' + ' --- |' * 11,
    ] + rows
    Path(a.out).write_text('\n'.join(lines) + '\n')
    Path(a.out).with_suffix('.json').write_text(json.dumps(dict(noise=noise, summary=summary, kept=len(kept),
                                                                dropped=dropped, forced=len(forced),
                                                                beats=total_beats), indent=1))
    print('\n'.join(lines))


if __name__ == '__main__':
    main()
