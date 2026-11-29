"""Plan v16's re-grade: v15's frozen re-baselined rules plus one rule, for row sets graded after the user's approval.

experiments/v15_regrade.py stays unchanged: every earlier step, and v15's evidence, keeps its gates. This module adds
one rule on top of v15_regrade.RULES, used by experiments/v16_benchmark only for the row sets it names
(ADDED_RULE_SETS: 'v16-held-out-5'). Adopted with the user's approval ("Yes, fix the gate", November 28, 2026).

Rule 'queued_rear_ineligible' (plan v16's Pasadena finding, documentation/v16-study-failure-analysis.md, Finding 1):
at a yield entry, while the car is at most WAIT_M_S fast, a decision is not graded (it counts as an ineligible
sample) when the environment's gap plan takes as the gap's rear a car queued behind us on our own approach: a
ramp-flow native ('ramp_*'), or a controlled car whose own entry is active from the same source lane. The plan comes
from traffic/highway_flow_context.merge_context, which takes the nearest car behind us on any lane, so the gate's road
target then cannot see the mainline car the driver must yield to. The rule reads only what the environment records,
never the driver's own state. v15's eligible_samples_only and its coverage guard (counted samples at least half the
window) then apply as before.

Offline, on the 19 v16 benchmark steps already recorded (experiments/v16_whatif_queued_rear.py): 26 cars go from fail
to pass and none the other way, for every driver from v5 to v11. Without the speed condition two passing cars would
fail (they drive through the entry in the band with a car following them).
"""
from __future__ import annotations

import gzip
import json
from pathlib import Path

from experiments import v15_regrade as G

RULE = 'queued_rear_ineligible'
WAIT_M_S = 3.


def queued_rear(line, agent):
    """True when this decision is graded under the rule's exception: at a yield entry, the car at most WAIT_M_S
    fast, and the gap plan's rear a car queued behind us on our own approach."""
    entry = line['agents'][agent]
    pre = (entry.get('v04_reward_audit') or {}).get('pre_action') or {}
    if ((pre.get('ego_state') or {}).get('speed') or 0.) > WAIT_M_S:
        return False
    follow = (pre.get('target') or {}).get('follow_gate') or {}
    plan = pre.get('gap_plan') or {}
    if not follow.get('yield_entry') or plan.get('slot') != 'between' or not plan.get('rear_id'):
        return False
    rear = plan['rear_id']
    if rear.startswith('ramp_'):
        return True
    other = line['agents'].get(rear)
    if other is None:
        return False
    mine = (pre.get('context') or {}).get('entry') or {}
    theirs = (((other.get('v04_reward_audit') or {}).get('pre_action') or {}).get('context') or {}).get('entry') or {}
    return bool(theirs.get('entry_active') and theirs.get('source_lane') and
                theirs.get('source_lane') == mine.get('source_lane'))


def read_steps(trace, agents):
    """v15_regrade.read_steps with the rule: a step the rule exempts is marked ineligible (and `queued_rear`)."""
    agents = set(agents)
    if isinstance(trace, (str, Path)):
        with gzip.open(trace, 'rt', encoding='utf-8') as handle:
            lines = [json.loads(line) for line in handle]
    else:
        lines = list(trace)
    steps = {a: [] for a in agents}
    for line in lines:
        for agent in agents:
            entry = (line.get('agents') or {}).get(agent)
            step = G.step_of(entry) if entry else None
            if step is None:
                continue
            exempt = bool(step['eligible'] and queued_rear(line, agent))
            steps[agent].append(dict(step, eligible=step['eligible'] and not exempt, queued_rear=exempt))
    return steps


def episode_steps(directory, report):
    """v15_regrade.episode_steps under the rule. The recorded quality is first reproduced without it
    (v15_regrade.check_parity on the unmodified steps), so the rule is the only difference."""
    directory = Path(directory)
    quality = report.get('quality_merges') or {}
    if not quality:
        return {}
    traces = sorted(directory.glob('episode-*/actions.jsonl.gz'))
    if len(traces) != 1:
        raise G.ParityMismatch(f'Expected one trace in {directory}')
    with gzip.open(traces[0], 'rt', encoding='utf-8') as handle:
        lines = [json.loads(line) for line in handle]
    G.check_parity(G.read_steps(lines, quality), report, where=str(directory))
    return read_steps(lines, quality)
