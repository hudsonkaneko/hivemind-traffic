"""Scratch probe (not for release): sawtooth / let-off measures for hivemind cars after warm-up, into layer_counts."""
from collections import defaultdict
DT = .1


class JerkProbe:
    name = 'jerk-probe'

    def __init__(self, env, legs, seed, settings=None):
        self.env, self.hive = env, frozenset(legs.hive)
        self.v, self.a, self.steps = {}, {}, 0
        self.hist = defaultdict(list)          # car -> recent (t, a)
        self.counts = defaultdict(int)

    def tick(self):
        t = self.steps * DT
        self.steps += 1
        c = self.counts
        for car in self.hive:
            st = self.env.states.get(car)
            if st is None:
                continue
            v = st['speed']
            if car in self.v:
                a = (v - self.v[car]) / DT
                if t >= 1200 and car in self.a:
                    j = (a - self.a[car]) / DT
                    c['hive_car_steps'] += 1
                    if abs(j) > 10: c['jerk_over_10'] += 1
                    if j > 20 and self.a[car] < -2: c['let_off_20'] += 1           # braking > 2 dropped in one step
                    h = self.hist[car]
                    h.append((t, a))
                    while h and t - h[0][0] > 1.: h.pop(0)
                    # sawtooth: within 1 s, brake > 2, ease to > -0.5, brake > 2 again
                    seq = [x for _, x in h]
                    if a < -2 and any(x > -.5 for x in seq[:-1]):
                        k = max(i for i, x in enumerate(seq[:-1]) if x > -.5)
                        if any(x < -2 for x in seq[:k]):
                            c['sawtooth'] += 1
                            h.clear()
                self.a[car] = a
            self.v[car] = v

    def release(self):
        pass
