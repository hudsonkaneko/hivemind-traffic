"""DRAFT, not approved, grades nothing: a lane-merge rule for plan v16's acceleration-lane roads (step A2b).

Plan v16's acceleration-lane plan (documentation/highway-merge-accel-lane-plan.md), decision v16-15 ("Yes, make it
fair", November 30, 2026): "a drafted grading rule for lane merges: the speed match measured against the target
lane's traffic, not the fall-in-behind plan. Checked on A2's rows; it comes back to the user before it grades
anything." No benchmark, gate, ledger or other module uses this file; it only re-grades recorded episodes offline.

Why. The rolling merge quality gate (experiments/run_highway_flow_rl_v05.development_gates, 'rolling_merge_quality')
counts the samples of a merging car's last 8 s whose speed is within 2 m/s of the environment's target. On an
acceleration lane that target is the environment's merge plan (traffic/highway_flow_rl_v03_rewards.merge_speed_target
with gap preparation), which mostly plans to fall in behind the next car of the left lane: step A2 found it asking
for a few m/s while the left lane ran at 12-27 m/s. v15's re-baselined rules (experiments/v15_regrade.RULES) grade a
merge without a yield entry on a reference that starts at the car's speed and moves toward that same target (R1,
'every_merge'), so a car that drives toward the left lane's speed misses however it merges.

The draft rule 'lane_merge_traffic', on top of v15's three rules, on plan v16's acceleration-lane roads only (the
episode's network.net.xml checksum is one of traffic/v16_accel_lane.CORRIDORS; elsewhere the draft is v15's rules
unchanged, so today's roads, including I-110's ending lanes, are graded as they are now). For a decision of a car on
an ending lane that must merge (its recorded target is eligible and has the obligations 'ending_lane' and
'merge_or_yield') with a known merge
target lane and no yield entry, the speed the reference moves toward is the target lane's traffic speed instead of
the recorded target: the merge gap's front car's speed (the environment's entry record: our speed plus its relative
speed), else its rear car's, else the target lane's speed limit (at most 26.8224 m/s); capped by every bound of the
recorded target (the occupied lanes' limits, the car ahead in our lane, the ending lane's runway, the target lane's
limit and, when recorded, the merge gap's front car). The gap plan's target is the only thing dropped. Everything
else is v15's: the window (merge completion - 8 s to the stable merge), R1's reference and its at-once stopping cap,
the 2 m/s tolerance, the 90% share, eligible samples only, and the stop, jerk, override and neighbour checks.

Known limits, to put to the user with the draft:
- The traffic speed comes from the environment's entry record (traffic/highway_merge_context.merge_target_context):
  the target lane's nearest front and rear cars within 120 m, found along both cars' routes, so through-lane cars
  upstream of the lane's start count (on step A2b's lane decisions its gaps equalled the lane-change mask's). With
  neither car in range the rule takes the target lane's limit, which can be above the traffic there.
- The ending lane's runway bound is kept: room for a 3.1 s lane change at the current speed plus a stop at
  2 m/s^2 (traffic/highway_flow_rl_v03_rewards.safe_speed_target). A car still running fast near the lane's end
  misses under it.

usage (offline, from the checkout root with .venv-traffic's Python):
  python -I experiments/v16_lane_merge_draft.py OUT SUMMARY_JSON [SUMMARY_JSON ...]
      SUMMARY_JSON: a code-check summary list whose entries name 'episode' (an episode-* directory whose parent
      holds report.json) and 'row'; writes OUT (JSON) and prints each row under the recorded gate, v15's rules and
      v15's rules with the draft.
"""
from __future__ import annotations

import gzip
import hashlib
import json
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))

from experiments import v15_regrade as G  # noqa: E402
from traffic import v16_accel_lane  # noqa: E402

RULE = 'lane_merge_traffic'
CAP_M_S = 26.8224
OBLIGATIONS = frozenset(('ending_lane', 'merge_or_yield'))
ACCEL_NETWORKS = frozenset(site['network_sha256'] for site in v16_accel_lane.CORRIDORS.values())


def on_accel_road(directory):
    """Whether an episode (its episode-* directory) ran on one of plan v16's acceleration-lane roads."""
    network = Path(directory) / 'network.net.xml'
    return network.is_file() and hashlib.sha256(network.read_bytes()).hexdigest() in ACCEL_NETWORKS


def goal(target, entry, speed):
    """The draft's speed for one decision (None when the rule does not apply to it).

    target: the recorded target (pre_action.target); entry: the recorded merge entry (pre_action.context.entry);
    speed: the car's speed before the action (pre_action.ego_state.speed)."""
    target, entry = target or {}, entry or {}
    if not target.get('eligible') or not OBLIGATIONS <= set(target.get('obligations') or ()):
        return None
    if not entry.get('known') or not entry.get('target_lane') or entry.get('entry_active') or not G.F.finite(speed):
        return None
    car = entry.get('front') or entry.get('rear')
    if car is not None:
        traffic = max(0., speed + car['relative_speed_m_s'])
    else:
        limit = entry.get('target_speed_limit')
        traffic = min(CAP_M_S, limit) if G.F.finite(limit) and limit > 0. else CAP_M_S
    caps = [b['ceiling_m_s'] for b in target.get('bounds') or () if G.F.finite(b.get('ceiling_m_s'))]
    return min([traffic] + caps)


def step_of(entry, applies=True):
    """v15's step with the draft's speed added (`lane_goal`, None where the rule does not apply)."""
    step = G.step_of(entry)
    if step is None:
        return None
    pre = entry['v04_reward_audit']['pre_action']
    step['lane_goal'] = goal(pre.get('target'), (pre.get('context') or {}).get('entry'),
                             (pre.get('ego_state') or {}).get('speed')) if applies else None
    return step


def read_steps(trace, agents, applies=True):
    """{agent: [step, ...]} from an action journal, as v15_regrade.read_steps with `lane_goal` added (always None
    unless `applies`: the episode ran on an acceleration-lane road)."""
    agents = set(agents)
    steps = {a: [] for a in agents}
    with gzip.open(trace, 'rt', encoding='utf-8') as handle:
        for line in handle:
            decoded = json.loads(line)
            for agent in agents:
                entry = (decoded.get('agents') or {}).get(agent)
                step = step_of(entry, applies) if entry else None
                if step is not None:
                    steps[agent].append(step)
    return steps


def with_draft(steps):
    """The steps with the draft's speed as the target the reference moves toward, where the rule applies."""
    return [dict(s, target=s['lane_goal']) if s['lane_goal'] is not None else s for s in steps]


def grade(steps, recorded, draft=True):
    """One car under v15's rules, with the draft on top when `draft`."""
    result = G.grade(with_draft(steps) if draft else steps, recorded, G.RULES)
    result.update(rules=list(G.RULES) + ([RULE] if draft else []),
                  draft_decisions=sum(s['lane_goal'] is not None for s in steps) if draft else 0)
    return result


def episode(directory):
    """One episode (an episode-* directory): parity with the recorded quality, then the recorded gate, v15's rules
    and v15's rules with the draft, per car and for the row."""
    directory = Path(directory)
    report = json.loads((directory.parent / 'report.json').read_text(encoding='utf-8'))
    quality = report.get('quality_merges') or {}
    applies = on_accel_road(directory)
    steps = read_steps(directory / 'actions.jsonl.gz', quality, applies) if quality else {}
    parity = G.check_parity(steps, report, str(directory)) if quality else None
    out = dict(parity=parity, accel_road=applies, cars={})
    graded = {}
    for name, draft in (('v15_rules', False), ('draft', True)):
        graded[name] = {agent: grade(steps[agent], recorded, draft) for agent, recorded in quality.items()}
        verdict = G.verdict(report, graded[name])
        out[name] = dict(passed=bool(verdict['passed']), failures=list(verdict['failures']))
    recorded = G.gates()(report)
    out['recorded'] = dict(passed=bool(recorded['passed']), failures=list(recorded['failures']))
    for agent in quality:
        out['cars'][agent] = dict(
            recorded=dict(qualified=quality[agent]['qualified'],
                          speed_match_fraction=round(quality[agent]['speed_match_fraction'], 3)),
            **{name: dict(qualified=graded[name][agent]['qualified'],
                          speed_match_fraction=round(graded[name][agent]['speed_match_fraction'], 3),
                          counted=graded[name][agent]['counted_samples'], samples=graded[name][agent]['samples'],
                          draft_decisions=graded[name][agent]['draft_decisions']) for name in graded})
    return out


def main(out, summaries):
    results = []
    for path in summaries:
        for entry in json.loads(Path(path).read_text(encoding='utf-8')):
            row = dict(summary=str(path), row=entry['row'], driver=entry.get('driver', 'rule:expert-v11'),
                       episode=entry['episode'], **episode(entry['episode']))
            results.append(row)
            print(Path(path).parent.name, row['driver'], 'row', row['row'],
                  '| recorded', 'pass' if row['recorded']['passed'] else 'FAIL',
                  '| v15 rules', 'pass' if row['v15_rules']['passed'] else 'FAIL',
                  '| draft', 'pass' if row['draft']['passed'] else 'FAIL', row['draft']['failures'],
                  {a: (c['v15_rules']['speed_match_fraction'], c['draft']['speed_match_fraction'])
                   for a, c in row['cars'].items()})
    Path(out).write_text(json.dumps(results, indent=1), encoding='utf-8')


if __name__ == '__main__':
    main(sys.argv[1], sys.argv[2:])
