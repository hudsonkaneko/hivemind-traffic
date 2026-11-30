"""Hive-mind MAPPO plan v01, Phase 1: the new measurements. What a call bought, and who paid for it.

Phase 0 found that helping is not free: in plan v16's model a ramp car crossed about 7 s sooner and the helper and the
cars behind it lost about 9 s between them. So the cost is measured for every call from the start (scenario D4,
"who pays"), beside the counts of what happened to each call.

For each call that was confirmed and acknowledged, from the simulator's own states at every decision:
- **the helper**: seconds lost against holding the speed it had when it agreed (the distance it fell back, over that
  speed), and its hardest braking. This can be negative: a helper that would have sped up anyway is measured against
  the speed it had, not the speed it was heading for. The cost against what it would have done without the call
  comes from running the same row with expert v12 (experiments/hivemind_check.py, "matched");
- **the car behind the helper** when it agreed (one of ours or a background car): the same two numbers;
- **the asker**: how long the call ran, its lowest speed in that time, and its speed when the call ended.

Over the episode: calls asked and how each ended (traffic/hivemind_call.tally), messages sent, delivered and lost
(traffic/hivemind_channel.Channel.report), and how often the user's "5 nearest" rule and the plan's rule named a
different group.

Pure: it is handed states and never reads the simulator itself. These are measurements, not gates.
"""
from __future__ import annotations

SCHEMA = 'hivemind_metrics_v01'
DT = .1


def _blank(car, state):
    return dict(car=car, reference_m_s=state['speed'], fell_back_m=0., hardest_m_s2=0., decisions=0)


def _add(entry, state, dt=DT):
    entry['fell_back_m'] += (entry['reference_m_s'] - state['speed']) * dt
    entry['hardest_m_s2'] = min(entry['hardest_m_s2'], state.get('acceleration', 0.))
    entry['decisions'] += 1


def _done(entry, ours):
    lost = entry['fell_back_m'] / entry['reference_m_s'] if entry['reference_m_s'] > 0. else 0.
    return dict(car=entry['car'], driver='ours' if entry['car'] in ours else 'background',
                speed_then_m_s=round(entry['reference_m_s'], 2), fell_back_m=round(entry['fell_back_m'], 2),
                lost_s=round(lost, 3), hardest_m_s2=round(entry['hardest_m_s2'], 3), decisions=entry['decisions'])


class Measurements:
    """Per-call costs and per-episode counts. See the module text."""

    def __init__(self):
        self.live = {}            # call id -> the running record
        self.calls = []           # finished records
        self.groups = []          # one entry per ask: both group rules on the same situation
        self.ours = set()

    def opened(self, t, call, asker, helper, behind, states):
        """A call was confirmed and acknowledged: start measuring its helper, the car behind it, and its asker."""
        if call in self.live or helper not in states or asker not in states:
            return
        self.live[call] = dict(call=call, asker=asker, start_t=t, helper=_blank(helper, states[helper]),
                               behind=_blank(behind, states[behind]) if behind in states else None,
                               asker_lowest_m_s=states[asker]['speed'], asker_speed_m_s=states[asker]['speed'])

    def observe(self, t, states, ours):
        """One decision: add it to every running call."""
        self.ours |= set(ours)
        for record in self.live.values():
            for who in ('helper', 'behind'):
                entry = record[who]
                if entry is not None and entry['car'] in states:
                    _add(entry, states[entry['car']])
            if record['asker'] in states:
                speed = states[record['asker']]['speed']
                record['asker_speed_m_s'] = speed
                record['asker_lowest_m_s'] = min(record['asker_lowest_m_s'], speed)

    def closed(self, t, call, outcome):
        """A call ended: keep its record."""
        record = self.live.pop(call, None)
        if record is None:
            return
        self.calls.append(dict(
            call=call, asker=record['asker'], outcome=outcome, start_t=record['start_t'], end_t=t,
            seconds=round(t - record['start_t'], 1), helper=_done(record['helper'], self.ours),
            behind=None if record['behind'] is None else _done(record['behind'], self.ours),
            asker_lowest_m_s=round(record['asker_lowest_m_s'], 2), asker_speed_m_s=round(record['asker_speed_m_s'], 2)))

    def grouped(self, t, asker, comparison):
        """An ask went out: note what each group rule would have named."""
        self.groups.append(dict(t=t, asker=asker, **comparison))

    def report(self, tally=None, channel=None):
        """The episode's numbers. Calls still running at the end are reported as they stand, outcome 'open'."""
        calls = list(self.calls)
        for call, record in sorted(self.live.items()):
            calls.append(dict(call=call, asker=record['asker'], outcome='open', start_t=record['start_t'], end_t=None,
                              seconds=None, helper=_done(record['helper'], self.ours),
                              behind=None if record['behind'] is None else _done(record['behind'], self.ours),
                              asker_lowest_m_s=round(record['asker_lowest_m_s'], 2),
                              asker_speed_m_s=round(record['asker_speed_m_s'], 2)))
        helpers = [c['helper'] for c in calls]
        behind = [c['behind'] for c in calls if c['behind']]
        paid = sum(h['lost_s'] for h in helpers) + sum(b['lost_s'] for b in behind)
        return dict(
            schema=SCHEMA, tally=tally, channel=channel, calls=calls,
            who_pays=dict(calls_measured=len(calls), helper_lost_s=round(sum(h['lost_s'] for h in helpers), 3),
                          behind_lost_s=round(sum(b['lost_s'] for b in behind), 3),
                          behind_background=sum(b['driver'] == 'background' for b in behind),
                          background_lost_s=round(sum(b['lost_s'] for b in behind if b['driver'] == 'background'), 3),
                          lost_s=round(paid, 3),
                          hardest_helper_m_s2=min((h['hardest_m_s2'] for h in helpers), default=None),
                          hardest_behind_m_s2=min((b['hardest_m_s2'] for b in behind), default=None)),
            groups=dict(asks=len(self.groups), same=sum(g['same'] for g in self.groups),
                        missed_by_nearest=sum(bool(g['missed_by_nearest']) for g in self.groups)),
            # each ask: what the user's rule (the 5 nearest) and the plan's rule would each have named
            group_asks=[dict(t=g['t'], asker=g['asker'], nearest=list(g['nearest']), relevant=list(g['relevant']))
                        for g in self.groups])
