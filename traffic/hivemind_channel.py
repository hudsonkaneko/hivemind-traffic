"""Hive-mind MAPPO plan v01, Phase 1: the channel that carries calls between our cars.

A call (traffic/hivemind_call.py) is a short exchange of named messages: ask, offer, confirm, ack, done, cancel. This
module is the radio they travel on. It is a model, not a simulator hook: no SUMO, no environment import, so it can be
tested alone and reused by the environment wrapper.

What it models, and nothing more:
- **Reach.** A copy is delivered only if sender and receiver are within `reach_m` in a straight line when it is
  delivered (decision H-8: 250 m for calls; the environment's status messages keep their own 150 m).
- **Delay.** A message sent at step s is delivered at step s + `delay_steps` (one step, 0.1 s, as the environment's
  status messages; 0 to 3 steps for scenario C1's 0 to 300 ms).
- **Loss.** Each copy is dropped with probability `loss`. The draw depends only on the seed, the step, the sender, the
  receiver and the sender's serial number, so the result does not depend on the order cars are processed in.
- **Silence.** A car listed in `silent` sends and receives nothing (scenario C2), and `outage(first, last)` drops
  everything between two steps (scenario C3).

Every copy is counted: sent, delivered, lost, out of reach, silenced, by message kind.
"""
from __future__ import annotations

import collections
import hashlib
import math

SCHEMA = 'hivemind_channel_v01'
REACH_M = 250.              # decision H-8 (documentation/hivemind-mappo-plan-v01.md)
DELAY_STEPS = 1
DT = .1


def draw(seed, step, sender, receiver, serial):
    """A number in [0, 1) fixed by its arguments (blake2b), so loss is reproducible and order-free."""
    text = f'{seed}|{step}|{sender}|{receiver}|{serial}'.encode('utf-8')
    return int.from_bytes(hashlib.blake2b(text, digest_size=8).digest(), 'big') / 2 ** 64


class Channel:
    """Named messages between cars, with reach, delay and loss. See the module text."""

    def __init__(self, reach_m=REACH_M, delay_steps=DELAY_STEPS, loss=0., seed=0):
        if reach_m <= 0 or delay_steps < 0 or not 0. <= loss <= 1.:
            raise ValueError('reach_m > 0, delay_steps >= 0 and 0 <= loss <= 1')
        self.reach_m, self.delay_steps, self.loss, self.seed = float(reach_m), int(delay_steps), float(loss), int(seed)
        self.queue = collections.defaultdict(list)          # delivery step -> [(sender, receiver, serial, message)]
        self.serial = collections.Counter()                 # sender -> messages sent so far
        self.counts = collections.Counter()
        self.silent = set()
        self.outages = []

    def outage(self, first_step, last_step):
        """Drop every copy that would be delivered from `first_step` to `last_step` inclusive."""
        self.outages.append((int(first_step), int(last_step)))

    def send(self, step, sender, message, to):
        """Queue one copy of `message` (a dict with a 'kind') from `sender` for each receiver in `to`."""
        if 'kind' not in message:
            raise ValueError('a message needs a kind')
        self.serial[sender] += 1
        serial = self.serial[sender]
        for receiver in sorted(set(to)):
            if receiver == sender:
                continue
            self._count('sent', message)
            if sender in self.silent:
                self._count('silenced', message)
                continue
            body = dict(message, sender=sender, sent_step=int(step))
            self.queue[int(step) + self.delay_steps].append((sender, receiver, serial, body))

    def deliver(self, step, positions):
        """{receiver: [messages]} due at `step`, given every car's (x, y) now. Order: by sender, then serial."""
        out = collections.defaultdict(list)
        down = any(first <= step <= last for first, last in self.outages)
        for sender, receiver, serial, body in sorted(self.queue.pop(int(step), []), key=lambda c: (c[0], c[2], c[1])):
            if down or receiver in self.silent or sender in self.silent:
                self._count('silenced', body)
            elif sender not in positions or receiver not in positions:
                self._count('out_of_reach', body)            # one of them has left the road
            elif math.dist(positions[sender], positions[receiver]) > self.reach_m:
                self._count('out_of_reach', body)
            elif self.loss and draw(self.seed, step, sender, receiver, serial) < self.loss:
                self._count('lost', body)
            else:
                self._count('delivered', body)
                out[receiver].append(body)
        return dict(out)

    def pending(self):
        return sum(len(v) for v in self.queue.values())

    def _count(self, what, message):
        self.counts[what] += 1
        self.counts[f'{what}:{message["kind"]}'] += 1

    def report(self):
        """Counts by outcome and by kind, for the episode's measurements."""
        return dict(schema=SCHEMA, reach_m=self.reach_m, delay_steps=self.delay_steps, loss=self.loss,
                    counts=dict(sorted(self.counts.items())))
