"""Hive-mind MAPPO plan v01, Phase 1: the call. One car asks nearby cars of ours for room, they answer with offers,
one gap is agreed, it opens, and the call ends.

This is the user's "scenario triggered as an action" (documentation/hivemind-mappo-plan-v01.md, "The call"). The
module is the conversation only. It has no SUMO and no geometry: the driver tells it what the car needs and what an
offer would cost, and it keeps the steps, the timeouts and the "one job at a time" rule. Messages travel on
traffic/hivemind_channel.Channel, so they can arrive late, be lost, or not arrive at all.

One `CallManager` per car. Each decision (0.1 s):
1. `receive(t, messages)`: what the channel delivered to this car;
2. the driver acts on it: `ask(...)` if the car needs room, `update(...)` while its call runs, `finish(...)` when it
   is in; `offering(t, offer_fn)` to answer other cars' asks; `withdraw(...)` if it can no longer help;
3. `step(t)`: timeouts and the confirm, returning the messages to send as [(message, [receivers])].

The steps, and how each survives a lost message:
- **Ask.** Sent to the named group every decision until each has answered or `offer_wait_s` has passed.
- **Offer.** A helper answers every ask it hears: 'rear' (it can be the car behind the gap, at this cost), 'front'
  (it will be ahead and can clear), or 'decline' with a reason. A car that is asking or helping declines ('busy').
- **Confirm.** The asker names the first car that would be behind it, among those that offered to be (and the car
  ahead, if it is ours). The plan's first draft took the cheapest offer. Code check 4 showed why that is wrong: a
  cheaper offer from the second car back is an offer of a different gap, one the asker cannot use until the first
  car has passed it, and that first car is then in the way. Cost now decides only whether a call is worth making.
  The confirm is repeated every decision with the asker's latest position and speed: it is the heartbeat the
  helper follows the asker's "ghost" from.
- **Ack.** The helper answers every confirm, so the asker knows it is still helping.
- **End.** `done` or `cancel` from the asker (sent three decisions running), `cannot` from the helper, silence for
  `silent_s` on either side, or `timeout_s` after the confirm. Everyone then drives as they do without a call.

Rules the plan sets, kept here:
- **One job at a time.** A car helps one call. A more urgent call (by `preempt_margin_s`) takes a helper over; a tie
  goes to the lower asker id. A car that just called waits `recall_wait_s` before calling again.
- **Lost messages end the call.** Silence longer than `silent_s` (0.5 s) cancels it.
- **A call never moves the asker.** It only says which gap is being opened. The asker's own gap and lane-change
  tests decide when it goes, and they live in the driver, not here.

Changed from the plan's first draft, with the reason: the time limit on a confirmed call is 15 s, not 10 s. Phase 0
found the gap-opening plans needed 3 to 14 s between the call and the crossing.
"""
from __future__ import annotations

SCHEMA = 'hivemind_call_v01'
SETTINGS = dict(
    group=5,                  # helpers named in one ask (the user's "5 closest cars")
    offer_wait_s=.4,          # the asker collects offers this long, then confirms
    silent_s=.5,              # a call ends when the other side has been silent this long
    timeout_s=15.,            # a confirmed call that is not done by then is cancelled
    recall_wait_s=3.,         # after its call ends, a car waits this long before asking again
    preempt_margin_s=2.,      # a helper leaves its call for one this much more urgent
    brake_weight_s=1.,        # ranking offers: seconds of cost per m/s^2 the helper would brake
    worth=0.,                 # confirm only if the asker's gain is at least `worth` times the group's cost
    closing_repeats=3,        # done and cancel are sent this many decisions running
)
REAR, FRONT, DECLINE = 'rear', 'front', 'decline'
OUTCOMES = ('done', 'cancelled', 'declined', 'not_worth', 'timed_out', 'silent', 'helper_cannot')
TOLERANCE = 1e-9


def offer_score(offer, settings=SETTINGS):
    """What an offer costs the group: the helper's lost time, the cars behind it, and its braking, in seconds."""
    return (offer.get('cost_s', 0.) + offer.get('behind_cost_s', 0.)
            + settings['brake_weight_s'] * offer.get('brake_m_s2', 0.))


def choose(offers, gain_s=None, settings=SETTINGS):
    """(the helper to put behind the gap, why not) among {helper: offer}: of the cars that offered to be behind the
    asker ('rear'), the one that reaches the merge point first (`passes_s`), the lower id on a tie: the car directly
    behind the gap the asker would arrive into. (None, 'declined') if nobody can; (None, 'not_worth') if the asker's
    `gain_s` is known and is under `worth` times that offer's cost in lost time."""
    rear = sorted((o.get('passes_s', float('inf')), h) for h, o in offers.items() if o.get('can') == REAR)
    if not rear:
        return None, 'declined'
    helper = rear[0][1]
    lost = offers[helper].get('cost_s', 0.) + offers[helper].get('behind_cost_s', 0.)
    if gain_s is not None and gain_s + TOLERANCE < settings['worth'] * lost:
        return None, 'not_worth'
    return helper, None


class CallManager:
    """One car's side of every call it is in. See the module text."""

    def __init__(self, car, settings=None):
        self.car = car
        self.settings = dict(SETTINGS, **(settings or {}))
        self.call = None              # the call this car is asking: dict(id, state, need, group, offers, ...)
        self.helping = None           # the call this car is helping: dict(call, asker, role, need, since_t, heard_t)
        self.asks = {}                # asks heard and not yet answered: call id -> message
        self.left = set()             # calls this car has withdrawn from: a late confirm does not bring it back
        self.events = []              # every step of every call, for the measurements
        self.outcomes = []            # how each call this car asked ended
        self.last_end_t = None
        self._serial = 0
        self._out = []                # [(message, receivers)] to send at the next step()
        self._closing = []            # [(message, receivers, repeats left)]

    # ----------------------------------------------------------------------- the asker's side

    def can_ask(self, t):
        """Whether this car may start a call now: it is in none, and its last one ended long enough ago."""
        if self.call is not None or self.helping is not None:
            return False
        return self.last_end_t is None or t - self.last_end_t >= self.settings['recall_wait_s'] - TOLERANCE

    def ask(self, t, need, urgency_s, group):
        """Start a call. `need` is what the helpers must know to cost an offer (the driver's own dict: where and when
        the car wants in, its speed and length). `group` is the cars to ask, most relevant first; at most
        `settings['group']` are named. False if this car may not ask now or nobody is in reach."""
        group = [g for g in group if g != self.car][:self.settings['group']]
        if not group or not self.can_ask(t):
            return False
        self._serial += 1
        self.call = dict(id=f'{self.car}#{self._serial}', state='asking', need=dict(need), urgency_s=float(urgency_s),
                         group=group, offers={}, start_t=t, rear=None, front=None, confirm_t=None, ack_t=None)
        self._log(t, 'ask', self.call['id'], group=list(group), urgency_s=float(urgency_s))
        return True

    def update(self, t, need, urgency_s=None):
        """Refresh what the asker tells its helpers (its position and speed now); call every decision."""
        if self.call is not None:
            self.call['need'] = dict(need)
            if urgency_s is not None:
                self.call['urgency_s'] = float(urgency_s)

    def finish(self, t, outcome='done', reason=None):
        """End this car's own call: 'done' once it is in and steady, or 'cancelled'."""
        if self.call is None:
            return
        if outcome not in OUTCOMES:
            raise ValueError(f'outcome: one of {OUTCOMES}')
        call, self.call = self.call, None
        kind = 'done' if outcome == 'done' else 'cancel'
        receivers = [c for c in (call['rear'], call['front']) if c] or [g for g in call['group'] if g in call['offers']]
        if receivers:
            self._closing.append((dict(kind=kind, call=call['id'], reason=reason or outcome), receivers,
                                  self.settings['closing_repeats']))
        self.last_end_t = t
        record = dict(call=call['id'], outcome=outcome, reason=reason, start_t=call['start_t'],
                      confirm_t=call['confirm_t'], end_t=t, rear=call['rear'], front=call['front'],
                      offers={h: o.get('can') for h, o in sorted(call['offers'].items())})
        self.outcomes.append(record)
        self._log(t, outcome, call['id'], reason=reason)

    # ----------------------------------------------------------------------- the helper's side

    def offering(self, t, offer_fn):
        """Answer every ask heard since the last decision. `offer_fn(ask message)` is the driver's costing: it
        returns dict(can=REAR|FRONT|DECLINE, cost_s, brake_m_s2, ...). A car that is asking or helping declines."""
        for cid, message in sorted(self.asks.items()):
            asker = message['sender']
            if self.call is not None:
                offer = dict(can=DECLINE, reason='asking')
            elif self.helping is not None and self.helping['call'] != cid and not self._more_urgent(message):
                offer = dict(can=DECLINE, reason='busy')
            else:
                offer = dict(offer_fn(message))
                if offer.get('can') not in (REAR, FRONT, DECLINE):
                    raise ValueError('an offer needs can = rear, front or decline')
            self._out.append((dict(offer, kind='offer', call=cid), [asker]))
            self._log(t, 'offer', cid, can=offer['can'], reason=offer.get('reason'))
        self.asks = {}

    def withdraw(self, t, reason):
        """This car can no longer help its call (a human driver cut in, its lane changed): tell the asker."""
        if self.helping is None:
            return
        helping, self.helping = self.helping, None
        self.left.add(helping['call'])
        self._closing.append((dict(kind='ack', call=helping['call'], state='cannot', reason=reason),
                              [helping['asker']], self.settings['closing_repeats']))
        self._log(t, 'withdraw', helping['call'], reason=reason)

    def _more_urgent(self, message):
        """Whether an ask or confirm should take this helper from the call it is in: more urgent by the margin, or
        equally urgent from a lower id."""
        mine = self.helping
        if message['urgency_s'] < mine['urgency_s'] - self.settings['preempt_margin_s']:
            return True
        return abs(message['urgency_s'] - mine['urgency_s']) < TOLERANCE and message['sender'] < mine['asker']

    # ----------------------------------------------------------------------- both sides

    def receive(self, t, messages):
        """Take in what the channel delivered to this car."""
        for m in messages:
            kind = m['kind']
            if kind == 'ask':
                if self.car in m.get('group', ()):
                    self.asks[m['call']] = m
            elif kind == 'offer':
                call = self.call
                if call and m['call'] == call['id'] and call['state'] == 'asking' and m['sender'] in call['group']:
                    call['offers'][m['sender']] = {k: v for k, v in m.items() if k not in ('kind', 'call')}
            elif kind == 'confirm':
                self._confirmed(t, m)
            elif kind == 'ack':
                self._acked(t, m)
            elif kind in ('done', 'cancel'):
                if self.helping and m['call'] == self.helping['call']:
                    self._log(t, 'released', m['call'], reason=m.get('reason'))
                    self.helping = None
                self.asks.pop(m['call'], None)

    def _confirmed(self, t, m):
        role = REAR if m.get('rear') == self.car else FRONT if m.get('front') == self.car else None
        if role is None:
            if self.helping and self.helping['call'] == m['call']:          # the asker chose another car
                self._log(t, 'released', m['call'], reason='not chosen')
                self.helping = None
            return
        if self.helping and self.helping['call'] == m['call']:
            self.helping.update(need=m['need'], heard_t=t, urgency_s=m['urgency_s'], role=role)
            return
        if m['call'] in self.left:                                           # it withdrew: its 'cannot' is on its way
            return
        if self.call is not None or (self.helping and not self._more_urgent(m)):
            self._out.append((dict(kind='ack', call=m['call'], state='cannot', reason='busy'), [m['sender']]))
            return
        if self.helping:                                                    # a more urgent call takes this helper
            old = self.helping
            self._closing.append((dict(kind='ack', call=old['call'], state='cannot', reason='preempted'),
                                  [old['asker']], self.settings['closing_repeats']))
            self._log(t, 'preempted', old['call'], by=m['call'])
        self.helping = dict(call=m['call'], asker=m['sender'], role=role, need=m['need'], since_t=t, heard_t=t,
                            urgency_s=m['urgency_s'])
        self._log(t, 'helping', m['call'], role=role)

    def _acked(self, t, m):
        call = self.call
        if not call or m['call'] != call['id'] or call['state'] != 'confirmed':
            return
        if m.get('state') == 'cannot':
            if m['sender'] == call['rear']:
                self.finish(t, 'helper_cannot', m.get('reason'))
            elif m['sender'] == call['front']:
                call['front'] = None                                         # the car ahead simply drives on
        elif m['sender'] == call['rear']:
            if call['ack_t'] is None:
                self._log(t, 'acked', call['id'], rear=call['rear'])
            call['ack_t'] = t

    def step(self, t):
        """Timeouts, the choice of an offer, and this decision's messages: [(message, [receivers])]."""
        s, call = self.settings, self.call
        if call and call['state'] == 'asking':
            waiting = [g for g in call['group'] if g not in call['offers']]
            if waiting and t - call['start_t'] < s['offer_wait_s'] - TOLERANCE:
                self._out.append((dict(kind='ask', call=call['id'], need=call['need'], urgency_s=call['urgency_s'],
                                       group=list(call['group'])), waiting))
            else:
                helper, why = choose(call['offers'], call['need'].get('gain_s'), s)
                if helper is None:
                    self.finish(t, why)
                else:
                    offer = call['offers'][helper]
                    leader = offer.get('leader')
                    front = leader if call['offers'].get(leader, {}).get('can') == FRONT else None
                    call.update(state='confirmed', rear=helper, front=front, confirm_t=t)
                    self._log(t, 'confirm', call['id'], rear=helper, front=front, cost_s=offer.get('cost_s'),
                              brake_m_s2=offer.get('brake_m_s2'))
        call = self.call
        if call and call['state'] == 'confirmed':
            heard = call['ack_t'] if call['ack_t'] is not None else call['confirm_t']
            if t - call['confirm_t'] > s['timeout_s'] + TOLERANCE:
                self.finish(t, 'timed_out')
            elif t - heard > s['silent_s'] + TOLERANCE:
                self.finish(t, 'silent')
            else:
                self._out.append((dict(kind='confirm', call=call['id'], rear=call['rear'], front=call['front'],
                                       need=call['need'], urgency_s=call['urgency_s']),
                                  [c for c in (call['rear'], call['front']) if c]))
        if self.helping:
            if t - self.helping['heard_t'] > s['silent_s'] + TOLERANCE:
                self._log(t, 'silent', self.helping['call'])
                self.helping = None
            else:
                self._out.append((dict(kind='ack', call=self.helping['call'], state='helping'),
                                  [self.helping['asker']]))
        out, self._out = self._out, []
        closing = []
        for message, receivers, left in self._closing:
            out.append((message, receivers))
            if left > 1:
                closing.append((message, receivers, left - 1))
        self._closing = closing
        return out

    # ----------------------------------------------------------------------- what the driver reads

    @property
    def role(self):
        """'asker' while this car's own call runs, 'rear' or 'front' while it helps one, else None."""
        return 'asker' if self.call else self.helping['role'] if self.helping else None

    def ghost(self, t):
        """While this car helps a call: the asker's latest need (its distance to the merge point, speed, length) and
        how old that is in seconds. None otherwise."""
        if not self.helping:
            return None
        return dict(self.helping['need'], asker=self.helping['asker'], role=self.helping['role'],
                    age_s=round(t - self.helping['heard_t'], 6))

    def _log(self, t, event, call, **extra):
        self.events.append(dict(t=t, car=self.car, event=event, call=call, **extra))


def tally(managers):
    """Counts over a set of managers, for the episode's measurements: calls asked and how each ended, and how many
    reached a confirm and an ack."""
    asked = [o for m in managers for o in m.outcomes]
    live = [m.call for m in managers if m.call]
    out = dict(calls=len(asked) + len(live), open=len(live),
               confirmed=sum(o['confirm_t'] is not None for o in asked) + sum(c['confirm_t'] is not None for c in live),
               acked=sum(1 for m in managers for e in m.events if e['event'] == 'acked'))
    for outcome in OUTCOMES:
        out[outcome] = sum(o['outcome'] == outcome for o in asked)
    return out
