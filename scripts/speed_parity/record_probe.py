import argparse, pickle, sys
from pathlib import Path
import os; sys.path.insert(0, os.environ.get('SIMROOT','/home/user/integ'))
from experiments import share_sweep
from traffic import la_sandbox as S
ap = argparse.ArgumentParser(); ap.add_argument('--arm', default='plain'); ap.add_argument('--minutes', type=float, default=1.)
ap.add_argument('--hook', default=None); ap.add_argument('--behaviour', default='none'); ap.add_argument('--out', required=True); a = ap.parse_args()
out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
keep = []; n = [0]
orig = S.Sandbox.step
def step(self):
    r = orig(self); n[0] += 1
    if n[0] % 5 == 0:
        env = self.env
        for ag, rec in self.last_records.items():
            st = env.states.get(ag) or {}
            inf = (self.last_infos or {}).get(ag, {})
            keep.append(dict(t=n[0]/10., agent=ag, v=rec.get('v'), target=rec.get('target'), plan=rec.get('plan'), source=rec.get('source'),
                curve=rec.get('curve'), v14=((getattr(env,'_v14_cache',{}) or {}).get(ag) or {}).get('target'), ceiling=rec.get('ceiling'), request=rec.get('request'), terms=rec.get('terms'),
                leaders=rec.get('leaders'), junction=bool(rec.get('junction')), allowed=st.get('allowed_speed'), lane=st.get('lane_id'),
                keys=sorted(rec.keys()), info={k: v for k, v in inf.items() if isinstance(v, (int, float, str, bool))}))
    return r
S.Sandbox.step = step
share_sweep.run_cell(1, 50, a.arm, out / 'cell', total=600, minutes=a.minutes, driver_hook=a.hook, behaviour=a.behaviour, quiet=False)
pickle.dump(keep, open(out / 'records.pkl', 'wb')); print('done', len(keep))
