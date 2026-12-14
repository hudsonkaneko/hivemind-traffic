"""Scratch probe (not for release): log every hard-braking step (> 3 m/s^2) of every car after warm-up."""
import os, csv
from collections import defaultdict, deque
DT, HARD = .1, 3.

class HBProbe:
    name = 'hb-probe'
    def __init__(self, env, legs, seed, settings=None):
        self.env, self.v = env, env.conn.vehicle
        self.hive = frozenset(legs.hive)
        self.speed, self.steps = {}, 0
        self.acc = defaultdict(lambda: deque(maxlen=16))
        self.lane, self.changed = {}, {}
        self.lead = defaultdict(lambda: deque(maxlen=11))
        self.f = open(os.environ['HB_OUT'], 'w', newline='')
        self.w = csv.writer(self.f)
        self.w.writerow(['t','car','hive','a','v','edge','lane','lead','lead_hive','gap','lead_v','lead_min_a','own_lc_s','cut_in','speed_mode','tau','prev_hard'])
        self.counts = {}
    def tick(self):
        t = self.steps * DT; self.steps += 1
        st = self.env.states
        acc = {}
        for car, s in st.items():
            sp = s['speed']
            if car in self.speed:
                acc[car] = (sp - self.speed[car]) / DT; self.acc[car].append(acc[car])
            self.speed[car] = sp
            edge, _, idx = s['lane_id'].rpartition('_')
            old = self.lane.get(car)
            if old and old[1] == edge and old[0] != idx: self.changed[car] = t
            self.lane[car] = (idx, edge)
        if t < 1198: return
        leaders = {}
        for car in st:
            try: ld = self.v.getLeader(car, 100.)
            except Exception: ld = None
            leaders[car] = ld
        if t < 1200:
            for car, ld in leaders.items(): self.lead[car].append((ld[0], ld[1]) if ld else (None, 1e9))
            return
        for car, a in acc.items():
            if a >= -HARD: continue
            s = st[car]
            try:
                ld = leaders.get(car); mode = self.v.getSpeedMode(car); tau = self.v.getTau(car)
            except Exception: continue
            hist = self.lead[car]; first = hist[0] if hist else None
            cut = bool(ld and first is not None and first[0] != ld[0] and (first[0] is None or ld[1] < first[1]))
            lv = self.speed.get(ld[0], '') if ld else ''
            lm = min(self.acc[ld[0]], default=0.) if ld else ''
            prev = self.acc[car][-2] if len(self.acc[car]) > 1 else 0.
            edge, _, idx = s['lane_id'].rpartition('_')
            self.w.writerow([round(t,1), car, int(car in self.hive), round(a,2), round(s['speed'],2), edge, idx,
                             ld[0] if ld else '', int(ld[0] in self.hive) if ld else '', round(ld[1],2) if ld else '',
                             lv if lv=='' else round(lv,2), lm if lm=='' else round(lm,2),
                             round(t - self.changed.get(car, -1e9),1) if car in self.changed else '', int(cut), mode, tau, int(prev < -HARD)])
        for car, ld in leaders.items(): self.lead[car].append((ld[0], ld[1]) if ld else (None, 1e9))
    def release(self): self.f.close()
