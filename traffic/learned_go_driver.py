"""Expert v12 with a learned go decision at yield lines, behind a safety supervisor.

The user, December 6, 2026, chose "option 2": fund a learned search on top of expert v12 with a safety supervisor,
trained on fresh seeds and never on la-sections-01's rows (documentation/la-sections-competency-v01.md).

**What is learned, and why this and not a residual on acceleration.** The hive-mind track's MAPPO changed no decision
because credit went to the wrong choices: an episode's return was shared by every choice in it
(documentation/hivemind-mappo-analysis-v01.md on branch 2026-11-29-hivemind-mappo). On la-sections-01 the failures
that are left are one decision: when a ramp car stops waiting for v12's gap and drives the merge gate's band instead.
Waiting too long fails the gate's speed match (rows 56-67); going blindly collides (the reference probe, 11 of 48
rows). So one decision per ramp car is learned, and each decision is credited with that car's own outcome:
- **the choice:** at each decision before its stop line, a ramp car of ours either leaves the decision to v12, or
  goes: it is committed (so v3's projections show it to our other cars) and drives the middle of the gate's band, as
  traffic/reference_probe.py does, until it reaches the shared lane. A go is kept (a crossing time is a commitment,
  as in Rios-Torres and Malikopoulos, IEEE T-ITS 2017) unless the supervisor aborts it;
- **the supervisor** (the priority-based safety supervisor of Chen et al., arXiv 2105.05701, in rule form): a go is
  allowed only when every car that will reach the shared lane after the ramp car can keep the environment's
  following gap plus 2 m behind it with steady braking of at most `ours_m_s2` (ours) or `human_m_s2` (SUMO's cars,
  which ignore a ramp car until it is on the junction), and the ramp car stays that gap behind every car that will
  be ahead of it while it climbs with the band after its line. A go whose check fails at `abort_ours_m_s2` /
  `abort_human_m_s2` is aborted while the car can still stop at `abort_stop_m_s2`; then v12 decides for the rest of
  that entry. A go is considered only within `go_within_m` of the stop line and `go_within_s` of the planned arrival:
  further out the arrival forecast still moves (code check lgc1: goes 100-128 m out were all aborted within 4 s);
- **the policy** (traffic/models/learned_go_<round>.json): two small networks over the features below, one for the
  chance that the car's own outcome is good if it goes now, one for that chance under v12 from here. The car goes
  when the first beats the second by `delta` and the supervisor allows it. This is a one-step improvement on v12 that
  only acts where data shows a gain (safe policy improvement with a baseline: Laroche et al., ICML 2019, SPIBB);
- **exploration** (driver `rule:expert-v12-goexplore`): each ramp car draws, from its row's seed, whether it never
  goes (`never_share`) or a per-decision chance of going at an allowed decision (`go_rates`). Draws come from a hash
  of the seed, the car and its first lane, so a row repeats exactly.

Every decision at a yield entry is recorded in expert.jsonl under `learngo`: the features, whether the supervisor
allows a go, the mode, and the exploration draw. Like expert v12 this driver reads the simulator's state directly.

Driver ids: `rule:expert-v12-goexplore` (exploration) and `rule:expert-v12-learngo-<round>` (a fitted policy). Change a
rule, a feature or SETTINGS and the ids must change with it.
"""
from __future__ import annotations

import hashlib
import json
import math
import random
from pathlib import Path

from traffic import v16_rule_expert_v12 as v12
from traffic.envgap_driver import after_line, crossing, front_clear, ramp_motion
from traffic.slot_driver import arrival, needed_brake

EXPLORE = 'rule:expert-v12-goexplore'
LEARNED_PREFIX = 'rule:expert-v12-learngo-'
MODELS = Path(__file__).resolve().parent / 'models'
SETTINGS = dict(
    ours_m_s2=2.5, human_m_s2=.5,                  # supervisor: a go needs every later car to make room with this
    abort_ours_m_s2=3.0, abort_human_m_s2=1.5,     # ...and is aborted when it fails at this,
    abort_stop_m_s2=3.0,                           # ...while the ramp car can stop at its line with this
    margin_m=2.0, window_s=4.0,                    # room over the environment's following gap, kept this long
    ramp_m_s2=1.5,                                 # the ramp car's climb in the arrival estimate: the band's rise
    after_m_s2=1.5, front_window_s=6.0,            # after its line it climbs with the band for this long
    step_s=.1, horizon_s=15.,
    rear_range_m=200.,                             # later cars checked within this of the merge point
    go_within_m=60., go_within_s=8.,               # a go is considered only this close to the line, and to arrival
    never_share=.3, go_rates=(.02, .05, .15, .5),  # exploration
    delta=.05,                                     # the learned policy goes when its gain is larger than this
)
FEATURES = ('speed', 'accel', 'to_stop', 'to_shared', 'band_low', 'band_high', 'road', 'band_gap',
            'plan_known', 'slot_between', 'slot_behind', 'slot_ahead', 'cross_s', 'cross_deficit', 'plan_target',
            'v12_committed', 'v12_dilemma', 'waited', 'waited_human', 'stop_need', 'rear_gap', 'rear_speed',
            'rear_ours', 'rear_need', 'human_need', 'lead_gap', 'lead_speed', 'arrive_s', 'arrive_m_s', 'since_s',
            'corridor_adams', 'corridor_pasadena', 'corridor_centre')
BIG = 200.                                         # a missing distance or time, in the features


def _num(value, default=0.):
    return float(value) if isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(value) \
        else default


def draw(seed, agent, lane, s=SETTINGS):
    """A ramp car's exploration draw: None (never goes) or its per-decision chance of going."""
    digest = hashlib.sha256(f'{seed}|{agent}|{lane}'.encode()).hexdigest()
    rng = random.Random(int(digest[:16], 16))
    if rng.random() < s['never_share']:
        return None, rng
    return rng.choice(s['go_rates']), rng


class Model:
    """Two small networks read from JSON (traffic/models): the chance of a good outcome if the car goes now, and if
    v12 decides from here. Pure Python, so every worker can load it."""

    def __init__(self, path):
        data = json.loads(Path(path).read_text(encoding='utf-8'))
        if tuple(data['features']) != FEATURES:
            raise ValueError(f'{path}: its features are not this driver\'s')
        self.data = data
        self.mean, self.std = data['mean'], data['std']

    @staticmethod
    def _forward(layers, x):
        for i, (w, b) in enumerate(layers):
            x = [sum(wi * xi for wi, xi in zip(row, x)) + bi for row, bi in zip(w, b)]
            if i < len(layers) - 1:
                x = [max(0., v) for v in x]
        return 1. / (1. + math.exp(-max(-30., min(30., x[0]))))

    def chances(self, features):
        x = [(features[k] - m) / s for k, m, s in zip(FEATURES, self.mean, self.std)]
        return self._forward(self.data['go'], x), self._forward(self.data['v12'], x)


class RuleExpert(v12.RuleExpert):
    """Expert v12 with a learned (or, for EXPLORE, random) go decision behind a supervisor. See the module text."""

    def __init__(self, env_source, *, record=True, hive=None, name=EXPLORE, settings=None):
        super().__init__(env_source, record=record)
        self.name = name
        unknown = set(settings or {}) - set(SETTINGS)
        if unknown:
            raise ValueError(f'Unknown learned-go settings {sorted(unknown)}')
        self.s = dict(SETTINGS, **(settings or {}))
        self.seed = int((hive or {}).get('seed', 0))
        self.model = None
        if name != EXPLORE:
            if not name.startswith(LEARNED_PREFIX):
                raise ValueError(f'Unknown learned-go driver {name!r}')
            self.model = Model(MODELS / f'learned_go_{name[len(LEARNED_PREFIX):]}.json')
        self._go_episode = None
        self._car = {}               # ramp car -> dict(mode, since, draw, rng, locked)

    def _fresh(self, env):
        key = str(getattr(env, 'directory', id(env)))
        if key != self._go_episode:
            self._go_episode, self._car = key, {}

    @staticmethod
    def _gate(env, agent):
        cache = (getattr(env, '_v14_cache', None) or {}).get(agent) or {}
        return (cache.get('target') or {}).get('follow_gate') or {}, cache.get('plan') or {}

    def _target(self, env, agent, state):
        car = self._car.get(agent)
        if car is not None and car['mode'] == 'go':
            gate, _ = self._gate(env, agent)
            low, high = gate.get('lower_m_s'), gate.get('upper_m_s')
            if isinstance(low, (int, float)) and isinstance(high, (int, float)):
                return .5 * (low + high), 'learngo'
        return super()._target(env, agent, state)

    # ------------------------------------------------------------------ features and the supervisor

    def _look(self, env, agent, state, entry, rears, decision):
        """(features, supervisor check at the go limits, check at the abort limits)."""
        s = self.s
        gate, plan = self._gate(env, agent)
        lane = entry.get('target_lane')
        to_stop = _num(entry.get('distance_to_start_m'), BIG)
        to_shared = _num(self._distances(env, agent).get(lane), BIG)
        low, high, road = _num(gate.get('lower_m_s')), _num(gate.get('upper_m_s')), _num(gate.get('road_target_m_s'))
        climb_to = max(high, road, state['speed'])
        motion = ramp_motion(state['speed'], climb_to, max(climb_to - state['speed'], 0.) / s['ramp_m_s2'] or s['step_s'],
                             s)
        got = arrival(motion, to_shared) if to_shared < BIG else None
        arrive_s, arrive_m_s = (got[0], max(got[1], 1.)) if got else (BIG, 0.)
        length = state.get('length', 5.)
        stream = sorted((theirs, v, vid) for _, v, theirs, vid, shared_lane in rears
                        if shared_lane == lane and theirs <= s['rear_range_m'])
        needs = {}
        for theirs, v, vid in stream:
            ours = vid in env.agents
            needs[vid] = (ours, theirs, v, None if got is None else
                          needed_brake(theirs, v, arrive_s, arrive_m_s, length, s['abort_ours_m_s2' if ours else
                                                                                  'abort_human_m_s2'], s))
        leaders = [(gap, vl) for gap, vl, _, _, shared_lane, _ in self.projections(env, agent)[0] if shared_lane == lane]
        start = crossing(motion, to_stop) if to_stop < BIG else None
        front = start is not None and front_clear(after_line(motion, start, max(high, road, motion[start][2]), s),
                                                  leaders, s)

        def allowed(ours_limit, human_limit):
            if got is None or start is None or not front:
                return False
            for ours, _, _, need in needs.values():
                if need is None or need > (ours_limit if ours else human_limit) + 1e-9:
                    return False
            return True

        rear = stream[0] if stream else None
        rear_need = max([n for o, _, _, n in needs.values() if o and n is not None] or [0.])
        human_need = max([n for o, _, _, n in needs.values() if not o and n is not None] or [0.])
        if any(n is None for _, _, _, n in needs.values()):
            rear_need = max(rear_need, s['abort_ours_m_s2'] + 1.)
        lead = min(leaders, default=None)
        waited = decision.get('waited_for') or []
        slot = plan.get('slot')
        case = str(lane or '')
        car = self._car.get(agent) or {}
        features = dict(
            speed=state['speed'], accel=_num(state.get('acceleration')), to_stop=to_stop, to_shared=to_shared,
            band_low=low, band_high=high, road=road, band_gap=state['speed'] - low,
            plan_known=float(bool(plan.get('known'))), slot_between=float(slot == 'between'),
            slot_behind=float(slot == 'behind_rear'), slot_ahead=float(slot == 'ahead_front'),
            cross_s=min(_num(plan.get('crossing_time_s'), BIG), BIG), cross_deficit=_num(plan.get('crossing_deficit')),
            plan_target=_num(plan.get('target_m_s'), state['speed']),
            v12_committed=float(bool(decision.get('committed'))), v12_dilemma=float(bool(decision.get('dilemma'))),
            waited=float(len(waited)), waited_human=float(sum(1 for w in waited if w not in env.agents)),
            stop_need=min(_num(decision.get('stop_need'), 20.), 20.),
            rear_gap=rear[0] - to_shared if rear else BIG, rear_speed=rear[1] if rear else 0.,
            rear_ours=float(bool(rear and rear[2] in env.agents)), rear_need=rear_need, human_need=human_need,
            lead_gap=lead[0] if lead else BIG, lead_speed=lead[1] if lead else 0.,
            arrive_s=min(arrive_s, BIG), arrive_m_s=arrive_m_s,
            since_s=env.time - car.get('since', env.time),
            corridor_adams=float('sb' in case[:3]), corridor_pasadena=float('nb' in case[:3]),
            corridor_centre=float('wb' in case[:3]))
        features = {k: round(float(v), 4) for k, v in features.items()}
        self._ours_behind = sorted(vid for vid, (ours, *_) in needs.items() if ours)   # recorded with the decision
        near = to_stop <= s['go_within_m'] and arrive_s <= s['go_within_s']
        return (features, near and allowed(s['ours_m_s2'], s['human_m_s2']),
                allowed(s['abort_ours_m_s2'], s['abort_human_m_s2']))

    # ------------------------------------------------------------------ the decision

    def _junction(self, env, agent, state, entry, rears, in_maneuver):
        self._fresh(env)
        decision = super()._junction(env, agent, state, entry, rears, in_maneuver)
        gate, _ = self._gate(env, agent)
        if decision is None or not gate.get('yield_entry'):
            self._car.pop(agent, None)
            return decision
        car = self._car.get(agent)
        if car is None or car.get('lane') != entry.get('target_lane'):
            rate, rng = draw(self.seed, agent, entry.get('target_lane'), self.s)
            car = self._car[agent] = dict(mode='v12', since=env.time, rate=rate, rng=rng, locked=False,
                                          lane=entry.get('target_lane'))
        features, may_go, holds = self._look(env, agent, state, entry, rears, decision)
        note = dict(x=features, allowed=may_go, mode=car['mode'], rate=car['rate'], behind=self._ours_behind)
        if car['mode'] == 'go':
            stop = features['to_stop']
            if not holds and state['speed'] ** 2 / (2. * max(stop - 1., .1)) <= self.s['abort_stop_m_s2']:
                car.update(mode='v12', locked=True)
                note.update(mode='v12', aborted=True)
        elif not car['locked'] and may_go:
            if self.model is None:
                go = car['rate'] is not None and car['rng'].random() < car['rate']
            else:
                p_go, p_v12 = self.model.chances(features)
                note.update(p_go=round(p_go, 4), p_v12=round(p_v12, 4))
                go = p_go - p_v12 > self.s['delta']
            if go:
                car['mode'] = 'go'
                note.update(mode='go', went=True)
        out = dict(decision, learngo=note)
        if car['mode'] == 'go':
            out = dict(out, committed=True)
            self._commit[agent] = out
            return dict(out, rear=None)          # v8 would hold it at no less than its speed; it drives the band
        return out
