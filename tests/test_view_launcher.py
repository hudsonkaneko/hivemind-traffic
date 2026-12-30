"""The 3D view launcher (tools/view_launcher/launcher.py): choices -> the exact command that starts the live view."""
import importlib.util
from pathlib import Path

from experiments import sumo_sweep
from scripts import live_isaac_viewer as V

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location('view_launcher', ROOT / 'tools' / 'view_launcher' / 'launcher.py')
L = importlib.util.module_from_spec(spec)
spec.loader.exec_module(L)
ISAAC = r'C:\isaacsim\python.bat'


def cmd(**choices):
    ok, args = L.command(choices, isaac=ISAAC, out='outputs/live-loop/test')
    assert ok, args
    return args


def value(args, flag):
    return args[args.index(flag) + 1]


def test_default_is_the_latest_release_on_the_city_model():
    args = cmd()
    assert args[:2] == [ISAAC, 'scripts/live_isaac_viewer.py']
    assert value(args, '--scene') == 'la-sumo-hive' and '--launch-server' in args
    assert value(args, '--road-model') == 'city'
    assert value(args, '--behaviour') == L.LAYERS['v8'][1]
    assert value(args, '--total') == '600' and value(args, '--share') == '50'
    assert value(args, '--out') == 'outputs/live-loop/test'


def test_city_tick_box_off_draws_the_standard_model():
    assert value(cmd(city=False), '--road-model') == 'standard'
    assert set(V.ROAD_MODELS) == {'standard', 'city'}


def test_layers_are_the_sweeps_release_arms_without_the_av_type():
    for release, (arm, behaviour) in L.LAYERS.items():
        layers = sumo_sweep.ARMS[arm].split('+')
        assert layers[0] == L.UNIFORM_AV.rstrip('+'), arm
        assert ('+'.join(layers[1:]) or 'none') == behaviour, release


def test_scene_specific_arguments():
    sumo = cmd(scene='la-sumo', cars=1400)
    assert value(sumo, '--total') == '1400' and '--behaviour' not in sumo and '--share' not in sumo
    sandbox = cmd(scene='la-sandbox')
    assert '--total' not in sandbox and '--behaviour' not in sandbox
    assert value(cmd(detailed=False), '--vehicle') == 'proxy'
    assert value(cmd(view='merge'), '--view') == 'merge'


def test_bad_choices_are_refused():
    for bad in (dict(cars=700), dict(share=120), dict(scene='i110'), dict(layers='v9'), dict(view='nowhere')):
        ok, reason = L.command(bad, isaac=ISAAC)
        assert not ok and isinstance(reason, str), bad


def test_every_argument_is_one_the_viewer_takes():
    text = (ROOT / 'scripts/live_isaac_viewer.py').read_text(encoding='utf-8')
    for args in (cmd(), cmd(scene='la-sumo'), cmd(scene='la-sandbox', detailed=False)):
        for a in args[2:]:
            if a.startswith('--'):
                assert f"parser.add_argument('{a}'" in text, a
        assert value(args, '--scene') in text


def test_print_mode(capsys):
    assert L.main(['--print', '--map', 'standard', '--layers', 'v3', '--cars', '1000']) == 0
    line = capsys.readouterr().out
    assert '--road-model standard' in line and '--total 1000' in line and 'CloseFollow' in line


def test_a_worktree_takes_the_car_models_of_its_main_checkout_and_a_clone_its_own(tmp_path):
    """A fresh clone draws block cars unless it has the models itself, wherever another checkout has them."""
    main = tmp_path / 'main'
    (main / '.git' / 'worktrees' / 'view').mkdir(parents=True)
    (main / '.git' / 'worktrees' / 'view' / 'commondir').write_text('../..\n', encoding='utf-8')
    tree = tmp_path / 'view'
    tree.mkdir()
    (tree / '.git').write_text(f"gitdir: {main / '.git' / 'worktrees' / 'view'}\n", encoding='utf-8')
    clone = tmp_path / 'clone'
    (clone / '.git').mkdir(parents=True)
    copy = tmp_path / 'copy'
    copy.mkdir()
    assert V.main_checkout(tree) == main.resolve()
    assert V.main_checkout(clone) == clone and V.main_checkout(copy) == copy
    car = main / 'vehicles/sim_ready/americano-i7-ev/v14/assets/vehicle.usda'
    car.parent.mkdir(parents=True)
    car.write_text('#usda 1.0\n', encoding='utf-8')
    assert V.simready_vehicle(tree, V.main_checkout(tree)) == car
    assert not V.simready_vehicle(clone, V.main_checkout(clone)).is_file()
