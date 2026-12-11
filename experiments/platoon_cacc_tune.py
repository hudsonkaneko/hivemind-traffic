"""Tune the CACC baseline's gains on validation seeds (never the evaluation seed), with and without the shield.

    python experiments/platoon_cacc_tune.py --out outputs/platoon-rl/cacc_tuning.json

Score, in order: fewest collisions over all validation sets, then most string-stable lines, then lowest RMS gap
error against the spacing target."""
from __future__ import annotations

import argparse
import itertools
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
import jax  # noqa: E402

from traffic import platoon_jax as P  # noqa: E402

VAL_SETS = {'mix': dict(emerg_share=.25), 'emergency': dict(p_brake=1., emerg_share=1.),
            'braking loss .5': dict(p_brake=1., loss=.5), 'h .3': dict(p_brake=1., h=.3)}


def score(fn, lines, seed0=777):
    ms = []
    for i, ov in enumerate(VAL_SETS.values()):
        s0 = P.reset(jax.random.PRNGKey(seed0 + i), lines, ov)
        ms.append(P.metrics(jax.device_get(P.rollout(fn, s0, P.EP_STEPS, jax.random.PRNGKey(5))), s0.p))
    col = sum(m['collision_rate'] for m in ms) / len(ms)
    stab = sum(m.get('string_stable_share', 0.) for m in ms) / len(ms)
    rms = sum(m['rms_gap_err_m'] for m in ms) / len(ms)
    return dict(collisions=col, string_stable=stab, rms_gap_err=rms, jerk=sum(m['rms_jerk'] for m in ms) / len(ms))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--out', default='outputs/platoon-rl/cacc_tuning.json')
    ap.add_argument('--lines', type=int, default=512)
    a = ap.parse_args()
    rows = []
    for shielded, kp, kd in itertools.product([False, True], [.1, .2, .4, .7], [.7, 1.2, 2., 3.]):
        base = P.tuned_cacc(kp, kd)
        fn = (lambda vw, o, base=base: P.shield(vw, base(vw))) if shielded else (lambda vw, o, base=base: base(vw))
        r = dict(shield=shielded, kp=kp, kd=kd, **score(fn, a.lines))
        rows.append(r); print(json.dumps(r), flush=True)
    best = {}
    for sh in (True, False):
        c = [r for r in rows if r['shield'] == sh]
        best['shield' if sh else 'no_shield'] = min(c, key=lambda r: (round(r['collisions'], 4), -r['string_stable'],
                                                                       r['rms_gap_err']))
    Path(a.out).parent.mkdir(parents=True, exist_ok=True)
    Path(a.out).write_text(json.dumps(dict(best=best, rows=rows, val_sets=list(VAL_SETS)), indent=1))
    print('best', json.dumps(best))


if __name__ == '__main__':
    main()
