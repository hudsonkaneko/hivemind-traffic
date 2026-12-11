"""A small scene for testing and debugging the cooperation layer (traffic/intent_coop.py): a few cars, ALL of them
policy cars, started on one stretch of the LA sandbox just before a split, so that most lane changes they need are
blocked by another hivemind car. Not a result: a place to see whether helping opens gaps, and to tune it.

    python experiments/coop_section.py --list                       # the stretches that end in a split
    python experiments/coop_section.py --arm on --seed 1 --out outputs/intent/section/on-s1
    python experiments/coop_section.py --arms --seeds 1 2 3 --out outputs/intent/section   # off, silent, on; a table

It is experiments/goal_legs_run.py with every car a policy car (the route layer and the cooperation bound on the
driver) and with the start places limited to a zone on the way that ends in the split (`--way`, default the first
of `--list`): from `--near` metres before the split, `--metres` long. After the start the cars drive the whole model
as always.
"""
import argparse
import json
import os
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))

ARMS = dict(off='none', silent='traffic.intent_coop:IntentCoopPolicySilent', on='traffic.intent_coop:IntentCoopPolicy',
            lanes='traffic.intent_coop:IntentCoopPolicy', **{'lanes-solo': 'traffic.intent_coop:IntentCoopPolicy'})
# early lane planning (traffic/lane_plan.py) on top of cooperation: its own driver hook
HOOKS = {'lanes': 'traffic.lane_plan:install_shared', 'lanes-solo': 'traffic.lane_plan:install_solo'}


def _next_ways(graph, lane):
    """The ways a normal lane leads to by its own links (through junction lanes)."""
    out, seen, todo = set(), set(), list(graph.links[lane])
    while todo:
        l = todo.pop()
        if l in seen:
            continue
        seen.add(l)
        if graph.lanes[l]['internal']:
            todo.extend(graph.links[l])
        else:
            out.add(graph.lanes[l]['edge'])
    return out


def splits(graph, keep):
    """[(way, lanes, metres, ways it splits into)]: circulating ways of 3 lanes or more whose lanes lead to
    different circulating ways, the widest and longest first."""
    found = []
    for edge in sorted(keep):
        lanes = graph.edges[edge]
        if len(lanes) < 3:
            continue
        nxt = [frozenset(w for w in _next_ways(graph, l) if w in keep) for l in lanes]
        ways = set().union(*nxt)
        if len(ways) >= 2 and any(n != ways for n in nxt) and all(nxt):
            found.append((edge, len(lanes), round(graph.lanes[lanes[0]]['length']), sorted(ways)))
    return sorted(found, key=lambda r: (-r[1], -r[2], r[0]))


class _Only:
    """The sandbox's graph with start places on the stretch's ways only (everything else is the graph's own)."""

    def __init__(self, graph, ways):
        self._graph = graph
        self.edges = {e: (lanes if e in ways else []) for e, lanes in graph.edges.items()}

    def __getattr__(self, name):
        return getattr(self._graph, name)


def run(arm, seed, cars, seconds, out, way=None, metres=200., near=400., listing=False):
    from traffic import la_sandbox as S
    from experiments import goal_legs_run as R
    place, note = S.place, {}

    def section_place(graph, keep, total, ours, seed, road_share=None, cars_per_km=None):
        found = splits(graph, keep)
        if listing:
            print(json.dumps([dict(way=w, lanes=n, metres=m, to=to) for w, n, m, to in found], indent=1))
            raise SystemExit(0)
        target = way or found[0][0]
        lanes = graph.edges[target]
        note.update(way=target, lanes=len(lanes), start_m_before_split=[near, near + metres])
        # every place on the way as a policy car's, in the sandbox's own random order; the first `total` of those
        # that lie in the start zone are kept
        rows = place(_Only(graph, {target}), keep, S.NAMES, S.NAMES, seed)
        zone = [r for r in rows
                if near <= graph.lanes[r['lane_id']]['length'] - float(r['position']) <= near + metres]
        return S._renumber(zone[:total])

    S.place = section_place
    try:
        summary = R.run(100., seed, cars, seconds / 60., 0., out, ARMS[arm], driver='policy',
                        driver_hook=HOOKS.get(arm) or os.environ.get('COOP_SECTION_HOOK', 'traffic.intent_coop:install'))
    finally:
        S.place = place
    summary['section'] = dict(note, cars=cars, arm=arm)
    coop = Path(out) / 'intent_coop.json'
    counts = json.loads(coop.read_text())['counts'] if coop.exists() else {}
    row = dict(arm=arm, seed=seed, cars=summary.get('placed'), collisions=summary['sumo_collisions_total'],
               teleports=summary['sumo_teleports'], missed_splits=summary['missed_splits'],
               arrivals=summary['arrivals'],
               gap_wait_s=None if not counts and arm == 'off' else .5 * counts.get('blocked_decisions', 0),
               behind_hivemind=counts.get('blocked_by_hivemind'), asks=counts.get('asks'),
               agreed=counts.get('agreed'), changed=counts.get('ended_changed'), way=note.get('way'))
    (Path(out) / 'section.json').write_text(json.dumps(row, indent=1), encoding='utf-8')
    return row


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--arm', choices=sorted(ARMS), default='on')
    ap.add_argument('--arms', action='store_true', help='all three arms for every seed, one process each, then a table')
    ap.add_argument('--seed', type=int, default=1)
    ap.add_argument('--seeds', nargs='+', type=int, default=None)
    ap.add_argument('--cars', type=int, default=20)
    ap.add_argument('--seconds', type=float, default=60.)
    ap.add_argument('--way', default=None, help='the way that ends in the split (see --list)')
    ap.add_argument('--near', type=float, default=400., help='the start zone begins this far before the split')
    ap.add_argument('--metres', type=float, default=200., help='and is this long')
    ap.add_argument('--which', nargs='+', default=['off', 'silent', 'on'], help='with --arms: which of them')
    ap.add_argument('--list', action='store_true')
    ap.add_argument('--out', default='outputs/intent/section')
    a = ap.parse_args()
    if a.arms:
        rows = []
        for seed in a.seeds or [a.seed]:
            jobs = []
            for arm in a.which:
                out = Path(a.out) / f'{arm}-s{seed}'
                out.mkdir(parents=True, exist_ok=True)
                cmd = [sys.executable, __file__, '--arm', arm, '--seed', str(seed), '--cars', str(a.cars), '--seconds',
                       str(a.seconds), '--metres', str(a.metres), '--near', str(a.near), '--out', str(out)] + (['--way', a.way] if a.way else [])
                jobs.append((out, subprocess.Popen(cmd, stdout=open(out / 'log.txt', 'w'), stderr=subprocess.STDOUT)))
            for out, job in jobs:
                job.wait()
                rows.append(json.loads((out / 'section.json').read_text()) if (out / 'section.json').exists()
                            else dict(arm=out.name, failed=job.returncode))
        keys = ['arm', 'seed', 'cars', 'collisions', 'teleports', 'missed_splits', 'arrivals', 'gap_wait_s',
                'behind_hivemind', 'asks', 'agreed', 'changed']
        print(' | '.join(keys))
        for r in rows:
            print(' | '.join(str(r.get(k, '')) for k in keys))
        return
    print(json.dumps(run(a.arm, a.seed, a.cars, a.seconds, a.out, a.way, a.metres, a.near, a.list), indent=1))


if __name__ == '__main__':
    main()
