"""Hive-mind MAPPO plan v01, Phase 3: the learned choices inside a call (traffic/hivemind_policy.py), their hooks in
the driver, their driver ids in the pool, and the learner's pieces (experiments/hivemind_train.py). No SUMO."""
import json
import math

import pytest
import torch

from experiments import hivemind_pool as HP
from experiments import hivemind_train as T
from experiments import v15_pool as P
from traffic import hivemind_call as C
from traffic import hivemind_driver as D
from traffic import hivemind_policy as POL
from traffic import hivemind_scenarios as S

NEED = dict(mode='stream', to_point_m=80., speed=12., length=4.8, eta_s=6., entry_speed=15., arrive_s=6.)
ME = dict(speed=24., to_point_m=150., human_behind=False, followers=1, own_merge=False)
AROUND = dict(ours_near=4, humans_near=2, queue_behind=1, calls_live=1)


def weights(seed=1):
    return T.export(T.make_net(seed, len(POL.LOCAL), POL.SETTINGS['hidden'], POL.SETTINGS['clamp']))


# --------------------------------------------------------------------------- the inputs

def test_a_choice_has_24_inputs_in_a_fixed_order_and_each_is_bounded():
    x = POL.local(POL.OFFER, NEED, 9., ME, AROUND, dict(cost_s=1.5, brake_m_s2=.6, opens_s=7.))
    assert len(x) == len(POL.LOCAL) == 24 and all(0. <= v <= 2. for v in x)
    named = dict(zip(POL.LOCAL, x))
    assert (named['ask'], named['offer'], named['stream'], named['timed'], named['ahead']) == (0., 1., 1., 1., 0.)
    assert named['asker_speed'] == pytest.approx(.4) and named['my_speed'] == pytest.approx(.8)
    assert named['cost'] == pytest.approx(.3) and named['brake'] == pytest.approx(.3) and named['followers'] == 1.
    assert named['ours_near'] == pytest.approx(.5) and named['humans_near'] == pytest.approx(.25)
    ask = dict(zip(POL.LOCAL, POL.local(POL.ASK, dict(mode='beside', to_point_m=1e9, speed=None, eta_s=math.inf,
                                                      ahead=True), None, {}, {}, group=3, refused_s=1.5)))
    assert (ask['ask'], ask['offer'], ask['stream'], ask['ahead'], ask['timed']) == (1., 0., 0., 1., 0.)
    assert ask['to_point'] == 2. and ask['eta'] == 0. and ask['asker_speed'] == 0.       # clipped; missing -> 0
    assert ask['group'] == pytest.approx(.6) and ask['refused'] == pytest.approx(.3) and ask['cost'] == 0.
    with pytest.raises(ValueError):
        POL.local('yield', NEED, 1., ME, AROUND)


def test_surroundings_count_what_is_near_and_the_scene_is_the_critics_alone():
    states = dict(agent_0=dict(x=0., y=0., speed=20., lane_id='a', lane_position=100.),
                  agent_1=dict(x=0., y=-60., speed=22., lane_id='a', lane_position=40.),     # ours, queued behind
                  main_3=dict(x=3.5, y=-90., speed=3., lane_id='a', lane_position=10.),      # 90 m back: not queued
                  main_4=dict(x=0., y=400., speed=25., lane_id='b', lane_position=5.))       # out of range
    around = POL.surroundings(states, {'agent_0', 'agent_1'}, 'agent_0', 2)
    assert around == dict(ours_near=1, humans_near=1, queue_behind=1, calls_live=2)
    g = POL.scene(states, {'agent_0', 'agent_1'}, merging=1, time_s=30., calls_live=1, helping=1)
    named = dict(zip(POL.GLOBAL, g))
    assert len(g) == len(POL.GLOBAL) == 12 and named['ours'] == pytest.approx(2 / 16.) and named['one'] == 1.
    assert named['humans_slowest'] == pytest.approx(.1) and named['ours_slow'] == 0. and named['time'] == pytest.approx(.3)


# --------------------------------------------------------------------------- the network, both sides

def test_the_workers_network_is_the_learners_to_seven_decimals():
    net = T.make_net(3, len(POL.LOCAL), POL.SETTINGS['hidden'], POL.SETTINGS['clamp'])
    policy = POL.Policy(T.export(net))
    for scale in (0., .3, 1., 2.):
        x = [scale * ((i * 7) % 5) / 4. for i in range(len(POL.LOCAL))]
        assert policy.logit(x) == pytest.approx(float(net(torch.tensor([x], dtype=torch.float64))[0]), abs=1e-5)
        assert abs(policy.logit(x)) < POL.SETTINGS['clamp'] and .119 < policy.prob(x) < .881
    assert policy.id == POL.digest(policy.weights) and len(policy.id) == 16
    with pytest.raises(ValueError):
        policy.logit([0.] * 3)
    bad = json.loads(json.dumps(policy.weights))
    bad['layers'][-1]['w'].append(bad['layers'][-1]['w'][0])
    with pytest.raises(ValueError):
        POL.check(bad)


def test_a_chooser_draws_the_same_choices_for_the_same_seed_and_records_the_rules_choice():
    policy = POL.Policy(weights())
    x, g = POL.local(POL.ASK, NEED, 5., ME, AROUND), [0.] * len(POL.GLOBAL)
    first, again, other = (POL.Chooser(policy, 'sample', seed=s) for s in (11, 11, 12))
    drawn = [[c.choose(POL.ASK, x, g, 1, .1 * i, 'agent_0')[0] for i in range(60)] for c in (first, again, other)]
    assert drawn[0] == drawn[1] != drawn[2] and 0 < sum(drawn[0]) < 60
    greedy = POL.Chooser(policy, 'greedy')
    assert {greedy.choose(POL.ASK, x, g, 1, 0., 'agent_0')[0] for _ in range(5)} == {int(policy.prob(x) >= .5)}
    teacher = POL.Chooser()
    assert [teacher.choose(POL.OFFER, x, g, t, 0., 'agent_1')[0] for t in (1, 0, 1)] == [1, 0, 1]
    assert teacher.log[1] == dict(t=0., car='agent_1', kind='offer', x=[round(v, 5) for v in x], g=g, teacher=0,
                                  action=0, p=None)
    assert teacher.report()['offer'] == dict(choices=3, chose_1=2, teacher_1=2, differs=0)
    first.reset()
    assert [first.choose(POL.ASK, x, g, 1, 0., 'agent_0')[0] for _ in range(60)] == drawn[0] and len(first.log) == 60
    with pytest.raises(ValueError):
        POL.Chooser(None, 'sample')


# --------------------------------------------------------------------------- the driver's two hooks

class Tracker:
    def __init__(self, status):
        self.status = status


class Road:
    """Two cars of ours in one lane and a background car; the driver's own lookups are stubbed in each test."""

    def __init__(self, tmp_path):
        self.states = dict(agent_0=dict(x=0., y=0., speed=10., lane_id='r', lane_position=50., length=4.8),
                           agent_1=dict(x=3., y=-70., speed=24., lane_id='m', lane_position=200., length=4.8),
                           main_2=dict(x=3., y=-130., speed=24., lane_id='m', lane_position=140., length=4.8))
        self.agents, self.time, self.directory, self.maneuvers = ['agent_0', 'agent_1'], 5., tmp_path, {}
        self.merge_trackers = dict(agent_0=Tracker('pending'), agent_1=Tracker(None))

    def _context(self, agent):
        return dict(neighbors=dict(own=dict(front=None, rear=None)))


def driver_with(road, chooser):
    driver = D.RuleExpert(lambda: road, record=False, hive=dict(HP._V04), chooser=chooser)
    driver._new_episode(road)
    driver.managers = {a: C.CallManager(a) for a in road.agents}
    driver._to_point = lambda env, car, need, helping=False: 260.
    return driver


def ask_message(need=None):
    return dict(kind='ask', call='agent_0#1', sender='agent_0', need=dict(need or NEED), urgency_s=7., sent_step=0)


def test_with_the_rules_choosing_an_offer_is_the_rule_drivers_and_every_choice_is_written(tmp_path):
    road = Road(tmp_path)
    plain = driver_with(road, None)
    taught = driver_with(road, POL.Chooser())
    for driver in (plain, taught):
        driver._tick = 0
    assert taught._offer(road, 'agent_1', ask_message(), 5.) == plain._offer(road, 'agent_1', ask_message(), 5.)
    road.merge_trackers['agent_1'] = Tracker('pending')                 # its own merge is still being graded
    assert taught._offer(road, 'agent_1', ask_message(), 5.) == plain._offer(road, 'agent_1', ask_message(), 5.) \
        == dict(can=C.DECLINE, reason='own merge')
    lines = [json.loads(line) for line in (tmp_path / 'hive-choices.jsonl').read_text().splitlines()]
    assert [(e['kind'], e['teacher'], e['action'], e['car']) for e in lines] == [('offer', 1, 1, 'agent_1'),
                                                                                  ('offer', 0, 0, 'agent_1')]
    assert len(lines[0]['x']) == len(POL.LOCAL) and len(lines[0]['g']) == len(POL.GLOBAL)
    assert dict(zip(POL.LOCAL, lines[1]['x']))['own_merge'] == 1.
    assert taught.hive_report()['choices']['offer'] == dict(choices=2, chose_1=1, teacher_1=1, differs=0)
    assert 'choices' not in plain.hive_report()                         # the rule driver's report is what it was


class Always:
    """A policy that always gives the same chance."""

    def __init__(self, p):
        self.p, self.id = p, 'f' * 16

    def prob(self, x):
        return self.p


def test_a_policy_can_decline_where_the_rules_offer_and_offer_where_they_decline(tmp_path):
    road = Road(tmp_path)
    no = driver_with(road, POL.Chooser(Always(0.), 'greedy'))
    no._tick = 0
    assert no._offer(road, 'agent_1', ask_message(), 5.) == dict(can=C.DECLINE, reason='chose not to')
    yes = driver_with(road, POL.Chooser(Always(1.), 'greedy'))
    yes._tick = 0
    road.merge_trackers['agent_1'] = Tracker('pending')
    offer = yes._offer(road, 'agent_1', ask_message(), 5.)
    assert offer['can'] == C.REAR and ('agent_1', 'agent_0#1') in yes._floor       # it helps, own merge or not
    yes._to_point = lambda env, car, need, helping=False: None                     # it cannot help at all:
    assert yes._offer(road, 'agent_1', ask_message(), 5.) == dict(can=C.DECLINE, reason='own merge')   # no choice
    assert yes.chooser.report()['offer']['choices'] == 1


# --------------------------------------------------------------------------- the pool's ids and row sets

def test_policy_driver_ids_carry_the_digest_and_the_pool_takes_them_as_rule_drivers(tmp_path):
    digest = HP.publish(tmp_path, weights())
    assert json.loads((tmp_path / f'hive-{digest}.json').read_text()) == weights() and len(digest) == 16
    assert HP.parse_policy(HP.TEACH) == ('teacher', None, None)
    assert HP.parse_policy(HP.sampled(digest, '2x007')) == ('sample', digest, '2x007')
    assert HP.parse_policy(HP.greedy(digest)) == ('greedy', digest, None)
    assert HP.parse_policy('rule:hivemind-v04') is None and HP.parse_policy('policy:abc') is None
    for bad in (HP.POLICY + 'g-123', HP.POLICY + 's-' + digest, HP.POLICY + 'g-' + digest + '-x', HP.POLICY + 'x'):
        with pytest.raises(ValueError):
            HP.parse_policy(bad)
        assert bad not in P.RULE_DRIVERS
    for good in (HP.TEACH, HP.greedy(digest), HP.sampled(digest, '1x000'), HP.V04, 'rule:expert-v12'):
        assert good in P.RULE_DRIVERS
    assert P.Task(S.TRAIN_SET, 0, HP.sampled(digest, '1x000')).driver.endswith('1x000')
    with pytest.raises(ValueError):
        P.Task(S.TRAIN_SET, 0, HP.POLICY + 'g-123')
    assert HP.hive_settings(HP.greedy(digest), dict(seed=5, hivemind=dict(loss=.1))) == dict(HP._V04, loss=.1, seed=5)


def test_the_new_row_sets_share_no_seed_and_stay_inside_the_reserved_range():
    from traffic import highway_flow_rl_v14_contract as contract
    cfg = contract.build_config(24)
    sets = {name: S.build(cfg, name) for name in S.ROW_SETS}
    assert {name: len(rows) for name, rows in sets.items()} == {
        'hivemind-p1': 90, 'hivemind-train': 240, 'hivemind-val': 60, 'hivemind-held-out': 100,
        'hivemind-val2': 100,                            # plan v02's fresh validation set (Phase 3)
        'hivemind-confirm-i110': 40,                     # decision H-23's confirmation rows, I-110 only
        'hivemind-stage': 2,                             # the showcase's staged scenes: demonstrations, not results
        'la-sections-01': 128,                           # competency rows on four parts of the LA model (traffic/la_sections.py)
        'la-sections-train-01': 576,                     # the learned go decision's training rows (merge rows, 48 new seeds)
        'la-sections-confirm-01': 128}                   # and its confirmation rows (8 new seeds, not run)
    seeds = {name: {row['seed'] for row in rows} for name, rows in sets.items()}
    names = list(seeds)
    assert all(not (seeds[a] & seeds[b]) for i, a in enumerate(names) for b in names[i + 1:])
    assert all(7400001 <= seed <= 7499999 for group in seeds.values() for seed in group)
    assert not any(row['hivemind'] for row in sets['hivemind-val'])                # no radio fault in validation
    assert sum(bool(row['hivemind']) for row in sets['hivemind-train']) == 40      # 10% loss on two roads
    assert sum(bool(row['hivemind']) for row in sets['hivemind-held-out']) == 20
    assert set(S.ROW_SETS) <= set(P.ROW_SETS)


# --------------------------------------------------------------------------- the learner's pieces

def car(last, below):
    return dict(last_t=last, below_5_s=below)


def test_an_episodes_score_is_trip_time_crawling_the_gate_and_safety_events():
    two = dict(agent_0=car(40., 4.), agent_1=car(60., 0.))
    assert T.score(two, {}, True, 80.) == pytest.approx(-(50. + .5 * 2.))
    assert T.score(two, {}, False, 80.) == pytest.approx(-(51. + 10.))
    assert T.score(two, dict(cut_ins=1, emergencies=1, controlled_emergencies=1), True, 80.) == pytest.approx(-81.)
    # a collision ends the episode early: every trip counts as the whole horizon, and 50 s more
    assert T.score(two, dict(collisions=1), False, 80.) == pytest.approx(-(80. + 1. + 10. + 50.))
    assert T.score({}, {}, True, 80.) is None


def samples(n=200):
    out = []
    for i in range(n):
        own = i % 4 == 0
        kind = POL.ASK if i % 3 == 0 else POL.OFFER
        me = dict(ME, own_merge=own and kind == POL.OFFER, speed=10. + i % 20)
        x = POL.local(kind, dict(NEED, to_point_m=20. + 3. * (i % 50)), 5., me, AROUND, dict(cost_s=.1 * (i % 9)))
        out.append(dict(x=x, g=[.1] * len(POL.GLOBAL), kind=kind, teacher=int(not me['own_merge'])))
    return out


def test_imitation_learns_the_rules_choices():
    data = samples()
    net, fit = T.fit_bc(data, seed=1)
    assert fit['agreement'] == 1. and fit['samples'] == 200
    # soft targets: the chance sits near 0.85 and 0.15, off the squash's limit, where an update can still move it
    assert fit['chance_where_rules_say_yes'] == pytest.approx(.85, abs=.02)
    assert fit['chance_where_rules_say_no'] == pytest.approx(.15, abs=.02)
    policy = POL.Policy(T.export(net))
    assert all((policy.prob(s['x']) >= .5) == bool(s['teacher']) for s in data)
    other, _ = T.fit_bc(data, seed=2)
    assert POL.digest(T.export(other)) != policy.id                     # another seed, another network


def state_for(net, seed=1):
    anchor = T.make_net(seed, len(POL.LOCAL), POL.SETTINGS['hidden'], POL.SETTINGS['clamp'])
    anchor.load_state_dict(net.state_dict())
    critic = T.make_net(seed + 1000, len(POL.LOCAL) + len(POL.GLOBAL), POL.SETTINGS['hidden'])
    return dict(net=net, anchor=anchor, critic=critic, returns=[],
                optimizer=T.actor_optimizer(net),
                value_optimizer=torch.optim.Adam(critic.parameters(), lr=T.PPO['value_lr']))


def test_an_update_moves_the_policy_toward_the_choice_that_paid_and_the_anchor_holds_it_back():
    data = samples()
    net, _ = T.fit_bc(data, seed=1)
    offers = [s for s in data if s['kind'] == POL.OFFER and s['teacher'] == 1]
    x = torch.tensor([s['x'] for s in offers], dtype=torch.float64)
    before = torch.sigmoid(net(x)).mean().item()
    state = state_for(net)
    # declining paid 5 s, offering cost 5 s: half of each
    batch = [dict(s, action=i % 2, ret=5. if i % 2 == 0 else -5.) for i, s in enumerate(offers)]
    state['returns'] = [b['ret'] for b in batch]
    log = T.ppo_update(state, batch, iteration=0)
    after = torch.sigmoid(net(x)).mean().item()
    assert after < before - .02 and log['samples'] == len(batch) and log['kl_to_imitation'] > 0.   # it really moves
    assert log['mean_change_in_p'] > .01
    assert log['anchor_weight'] == 1. and log['p_offer'] == pytest.approx(after, abs=1e-3) and log['p_ask'] is None
    held, _ = T.fit_bc(data, seed=1)                                    # the same update with a heavy anchor
    held_state = state_for(held)
    held_state['returns'] = list(state['returns'])
    saved = T.PPO['anchor']
    T.PPO['anchor'] = 200.
    try:
        T.ppo_update(held_state, batch, iteration=0)
    finally:
        T.PPO['anchor'] = saved
    assert before - torch.sigmoid(held(x)).mean().item() < before - after
    assert T.ppo_update(state, [], iteration=1) == dict(samples=0)


def test_a_batch_that_returned_exactly_what_the_rules_do_moves_nothing():
    data = samples()
    net, _ = T.fit_bc(data, seed=1)
    x = torch.tensor([s['x'] for s in data], dtype=torch.float64)
    before = torch.sigmoid(net(x)).clone()
    state = state_for(net)
    assert float(state['critic'](torch.zeros(3, len(POL.LOCAL) + len(POL.GLOBAL), dtype=torch.float64)).abs().max()) == 0.
    batch = [dict(s, action=i % 2, ret=0.) for i, s in enumerate(data)]
    state['returns'] = [0.] * 32
    log = T.ppo_update(state, batch, iteration=0)
    assert float((torch.sigmoid(net(x)) - before).abs().max()) < 1e-9 and log['mean_change_in_p'] == 0.


def test_a_choice_that_followed_the_rules_is_not_blamed_for_a_different_choice_elsewhere():
    data = samples()
    net, _ = T.fit_bc(data, seed=1)
    x = torch.tensor([s['x'] for s in data], dtype=torch.float64)
    before = torch.sigmoid(net(x)).clone()
    state = state_for(net)
    # every choice here is the rules', in episodes that went 6 s worse than the rule driver's (someone else's doing)
    batch = [dict(s, action=s['teacher'], ret=-6.) for s in data]
    state['returns'] = [-6., 0., 0., 0.]
    log = T.ppo_update(state, batch, iteration=0)
    assert float((torch.sigmoid(net(x)) - before).abs().max()) < 1e-9
    assert (log['differing'], log['differing_that_paid'], log['differing_that_cost']) == (0, 0, 0)
    # and the critic has learned from them what following the rules returned there
    xg = torch.tensor([s['x'] + s['g'] for s in data], dtype=torch.float64)
    assert float(state['critic'](xg).mean()) < -.5
    # one differing choice in such an episode is then judged against that, not against 0
    one = [dict(data[1], action=1 - data[1]['teacher'], ret=-6.)] + batch[2:]
    log = T.ppo_update(state, one, iteration=1)
    assert log['differing'] == 1 and log['differing_that_cost'] <= 1


# --------------------------------------------------------------------------- the policy fitted offline

def test_the_additive_model_shares_an_episodes_return_among_its_differing_choices():
    """Flipping pays 3 s where the asker is fast and costs 2 s where it is slow; an episode with several flips
    returns their sum. Crediting each flip with the whole episode would get the slow ones wrong."""
    import random
    from experiments import hivemind_offline as O
    rng = random.Random(4)
    named = {name: i for i, name in enumerate(POL.LOCAL)}

    def choice():
        x = POL.local(POL.OFFER, dict(NEED, speed=rng.uniform(2., 28.)), 5., dict(ME, speed=rng.uniform(5., 28.)), AROUND)
        return x, (3. if x[named['asker_speed']] > .5 else -2.)
    data = []
    for row in range(200):
        flips = [choice() for _ in range(rng.choice((0, 1, 1, 2, 3)))]
        data.append(dict(row=row, ret=sum(v for _, v in flips), flips=[x for x, _ in flips], other=0))
    data.append(dict(row=3, ret=-40., flips=[choice()[0]], other=1))        # a "rules said no" flip: left out
    effect, report = O.fit_effect(data, dict(O.SETTINGS, epochs=1500))
    assert report['held_back_loss'] < .3 * report['held_back_loss_predicting_0']
    assert report['sign_right_where_it_changed'] >= .85 and report['their_mean_return_s'] > 2.
    samples = []
    for _ in range(60):
        x, worth = choice()
        samples.append(dict(x=x, kind=POL.OFFER, teacher=1, worth=worth))
    samples.append(dict(x=samples[0]['x'], kind=POL.OFFER, teacher=0, worth=9.))     # the rules said no: never flipped
    labels, flipped = O.improved(samples, effect, margin_s=.5)
    right = sum((label['teacher'] == 0) == (s['worth'] > 0.) for label, s in zip(labels[:-1], samples[:-1]))
    assert right >= 57 and labels[-1]['teacher'] == 0 and labels[-1]['rules'] == 0
    assert flipped == dict(ask=0, offer=sum(label['teacher'] == 0 for label in labels[:-1]))
