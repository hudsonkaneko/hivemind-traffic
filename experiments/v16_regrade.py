"""Plan v16's re-grade: v15's frozen re-baselined rules plus one rule, for row sets graded after the user's approval.

experiments/v15_regrade.py stays unchanged: every earlier step, and v15's evidence, keeps its gates. This module adds
one rule on top of v15_regrade.RULES, used by experiments/v16_benchmark only for the row sets it names
(ADDED_RULE_SETS: 'v16-held-out-5'; 'v16-held-out-6' also takes a second rule, below). Adopted with the user's
approval ("Yes, fix the gate", November 28, 2026).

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

Plan v16's decision v16-7, option 1 (the user's answer, "Option 1: widen, run", November 28, 2026), for the row sets
experiments/v16_benchmark names in WIDE_RULE_SETS ('v16-held-out-6'): the rule applies while the car is at most
WIDE_WAIT_M_S (5 m/s) fast rather than WAIT_M_S, and rule 'unreachable_pass_waived' (PASS_RULE) drops the passing
gate's failure on an Adams passing row (experiments/v16_adams_reach.CASE) when no controlled car could have passed
the slow leader before it leaves the road, even at the speed cap from its first record
(experiments/v16_adams_reach.episode_reach). Every other gate still applies. Sized after held-out-5 on the recorded
steps (post hoc, not a result): at 5 m/s no passing row is lost on any step (at 6 m/s or more, one is), and no
passing Adams row is out of reach on any step.
"""
from __future__ import annotations

import gzip
import json
from pathlib import Path

from experiments import v15_regrade as G
from experiments import v16_adams_reach as AR

RULE = 'queued_rear_ineligible'
WAIT_M_S = 3.
WIDE_WAIT_M_S = 5.                    # decision v16-7 option 1 (experiments/v16_benchmark.WIDE_RULE_SETS)
PASS_RULE = 'unreachable_pass_waived'


def queued_rear(line, agent, wait_m_s=None):
    """True when this decision is graded under the rule's exception: at a yield entry, the car at most `wait_m_s`
    fast (WAIT_M_S unless given), and the gap plan's rear a car queued behind us on our own approach."""
    entry = line['agents'][agent]
    pre = (entry.get('v04_reward_audit') or {}).get('pre_action') or {}
    if ((pre.get('ego_state') or {}).get('speed') or 0.) > (WAIT_M_S if wait_m_s is None else wait_m_s):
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


def read_steps(trace, agents, wait_m_s=None):
    """v15_regrade.read_steps with the rule (at `wait_m_s`, WAIT_M_S unless given): a step the rule exempts is marked
    ineligible (and `queued_rear`)."""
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
            exempt = bool(step['eligible'] and queued_rear(line, agent, wait_m_s))
            steps[agent].append(dict(step, eligible=step['eligible'] and not exempt, queued_rear=exempt))
    return steps


def episode_steps(directory, report, wait_m_s=None):
    """v15_regrade.episode_steps under the rule (at `wait_m_s`, WAIT_M_S unless given). The recorded quality is first
    reproduced without it (v15_regrade.check_parity on the unmodified steps), so the rule is the only difference."""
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
    return read_steps(lines, quality, wait_m_s)


def waive_unreachable_pass(verdict, case, directory, report):
    """Rule 'unreachable_pass_waived' (decision v16-7 option 1): `verdict` (v15_regrade.verdict) without the passing
    gate's failure when `case` is the Adams passing case and no controlled car could have passed the slow leader
    before it leaves the road (experiments/v16_adams_reach.episode_reach on the recorded episode in `directory`).
    Every other failure stands. Returns (verdict, the reach check or None when the rule does not apply); a waived
    verdict is a new dict with waived=['passing']."""
    if 'passing' not in verdict['failures'] or case != AR.CASE:
        return verdict, None
    reach = AR.episode_reach(directory, report)
    if reach['reachable']:
        return verdict, reach
    failures = [f for f in verdict['failures'] if f != 'passing']
    return dict(verdict, passed=not failures, failures=failures, waived=['passing']), reach
