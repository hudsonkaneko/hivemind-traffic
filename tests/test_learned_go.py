"""The learned go decision: exploration draws, the model file, SUMO log parsing, row sets and registration."""
import json

import pytest

from traffic import learned_go_driver as LG
from experiments import learned_go_train as T


def test_draw_repeats_and_varies():
    assert LG.draw(7408001, 'agent_3', 'sb2_0')[0] == LG.draw(7408001, 'agent_3', 'sb2_0')[0]
    draws = {LG.draw(seed, 'agent_0', 'sb2_0')[0] for seed in range(7408001, 7408101)}
    assert None in draws and draws - {None} <= set(LG.SETTINGS['go_rates'])
    nevers = sum(LG.draw(seed, 'agent_0', 'sb2_0')[0] is None for seed in range(7408001, 7409001))
    assert 230 < nevers < 370                     # never_share 0.3 of 1,000


def _model(tmp_path, go_bias, v12_bias):
    n = len(LG.FEATURES)
    layers = lambda bias: [[[[0.] * n], [0.]], [[[0.]], [bias]]]
    data = dict(features=list(LG.FEATURES), mean=[0.] * n, std=[1.] * n, go=layers(go_bias), v12=layers(v12_bias))
    path = tmp_path / 'learned_go_test.json'
    path.write_text(json.dumps(data))
    return path


def test_model_reads_both_heads(tmp_path):
    model = LG.Model(_model(tmp_path, 2., -2.))
    p_go, p_v12 = model.chances({k: 1. for k in LG.FEATURES})
    assert p_go == pytest.approx(1 / (1 + 2.718281828 ** -2), rel=1e-4)
    assert p_v12 == pytest.approx(1 - p_go, rel=1e-4)


def test_model_rejects_other_features(tmp_path):
    path = _model(tmp_path, 0., 0.)
    data = json.loads(path.read_text())
    data['features'] = data['features'][:-1]
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        LG.Model(path)


def test_sumo_log_parsing(tmp_path):
    episode = tmp_path / 'episode-1'
    episode.mkdir()
    (episode / 'sumo-errors.log').write_text(
        "Warning: Vehicle 'agent_14'; junction collision with vehicle 'agent_8', lane=':n1_1_0', gap=-1.00, "
        "latGap=0.00, time=12.10, stage=move.\n"
        "Warning: Vehicle 'main_3' performs emergency braking on lane 'sb2_0' with decel=9.00, wished=4.50, "
        "severity=1.00, time=12.80.\n")
    collisions, emergencies = T.sumo_events(tmp_path)
    assert collisions == [('agent_14', 'agent_8', 12.1)]
    assert emergencies == [('main_3', 12.8)]


def test_drivers_and_row_sets_registered():
    from experiments import hivemind_pool as H
    from experiments import hivemind_benchmark as B
    from traffic import la_sections
    assert H.GOEXPLORE == LG.EXPLORE and all(d.startswith(LG.LEARNED_PREFIX) for d in H.LEARNGO)
    assert B.PHASES['lg'] == 'hivemind-16' and B.ALLOWANCE['hivemind-16']['seconds'] == 7200.
    assert not set(la_sections.TRAIN_SEEDS) & set(la_sections.SEEDS)
    assert not set(la_sections.CONFIRM_SEEDS) & (set(la_sections.SEEDS) | set(la_sections.TRAIN_SEEDS))
    with pytest.raises(ValueError):
        LG.RuleExpert(lambda: None, name='rule:expert-v12-other')
    with pytest.raises(ValueError):
        LG.RuleExpert(lambda: None, settings=dict(nope=1))
