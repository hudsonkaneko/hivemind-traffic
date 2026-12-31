"""The 3D view launcher (tools/view_launcher/launcher.py): choices -> the exact command that starts the live view."""
import importlib.util
import re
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


def version(text):
    return tuple(int(n) for n in text.lstrip('v').split('.'))


def test_latest_release_is_the_newest_release_guide():
    """A newer release guide in documentation/ without LATEST_RELEASE moved on to it fails here."""
    guides = [m.group(1) for f in (ROOT / 'documentation').glob('release-v*.md')
              if (m := re.fullmatch(r'release-(v\d+(?:\.\d+)*)\.md', f.name))]
    assert max(guides, key=version) == sumo_sweep.LATEST_RELEASE
    assert sumo_sweep.LATEST_ARM in sumo_sweep.ARMS


def test_layers_are_the_latest_release_arm_without_the_av_type():
    layers = sumo_sweep.ARMS[sumo_sweep.LATEST_ARM].split('+')
    assert layers[0] == L.UNIFORM_AV.rstrip('+')
    assert ('+'.join(layers[1:]) or 'none') == L.BEHAVIOUR
    assert L.RELEASE == sumo_sweep.LATEST_RELEASE and L.release_title()


def test_default_is_the_latest_release_on_the_city_model():
    args = cmd()
    assert args[:2] == [ISAAC, 'scripts/live_isaac_viewer.py']
    assert value(args, '--scene') == 'la-sumo-hive' and '--launch-server' in args
    assert value(args, '--road-model') == 'city' and value(args, '--vehicle') == 'full'
    assert value(args, '--behaviour') == L.BEHAVIOUR
    assert value(args, '--total') == '600' and value(args, '--share') == '50'
    assert value(args, '--view') == 'free' and value(args, '--out') == 'outputs/live-loop/test'


def test_the_choices_left_in_the_window():
    assert value(cmd(city=False), '--road-model') == 'standard'
    assert set(V.ROAD_MODELS) == {'standard', 'city'}
    assert value(cmd(detailed=False), '--vehicle') == 'proxy'
    big = cmd(cars=2000, share=80)
    assert value(big, '--total') == '2000' and value(big, '--share') == '80'
    assert value(big, '--behaviour') == L.BEHAVIOUR


def test_bad_choices_are_refused():
    for bad in (dict(cars=700), dict(share=120), dict(share=-1)):
        ok, reason = L.command(bad, isaac=ISAAC)
        assert not ok and isinstance(reason, str), bad


def test_every_argument_is_one_the_viewer_takes():
    text = (ROOT / 'scripts/live_isaac_viewer.py').read_text(encoding='utf-8')
    for args in (cmd(), cmd(detailed=False, city=False)):
        for a in args[2:]:
            if a.startswith('--'):
                assert f"parser.add_argument('{a}'" in text, a
        assert value(args, '--scene') in text and value(args, '--view') in V.VIEWS


def test_print_mode(capsys):
    assert L.main(['--print', '--map', 'standard', '--cars', '1000']) == 0
    line = capsys.readouterr().out
    assert '--road-model standard' in line and '--total 1000' in line and L.BEHAVIOUR in line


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
