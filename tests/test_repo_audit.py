"""The repository holds only what the release needs, and nothing in it points at something missing.

tools/repo_audit.py does the checking; these tests run it on the tree, show that it catches each kind of breakage,
and import every Python module of the repository in a fresh interpreter (a module can name a file that exists and
still fail to load).
"""
import subprocess
import sys
import textwrap
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'tools'))
import repo_audit  # noqa: E402


def test_tree_passes_the_audit():
    repo, why, orphans, problems, notes = repo_audit.audit()
    assert problems == []
    assert orphans == []
    assert len(why) == len(repo.files)


def test_audit_catches_each_kind_of_breakage():
    repo = repo_audit.Repo()

    def add(path, text):
        repo.files.append(path)
        repo.fileset.add(path)
        repo._text[path] = text

    def edit(path, extra):
        repo._text[path] = repo.text(path) + extra

    add('experiments/forgotten_probe.py', 'x = 1\n')                            # nothing references it
    add('policies/versions/old_policy.py', 'x = 1\n')                           # under a removed folder
    edit('experiments/sumo_sweep.py', '\nimport traffic.no_such_layer\n')       # dangling import
    edit('experiments/sumo_sweep.py', "\nARM = 'traffic.sumo_follow:NoSuchClass'\n")   # dangling arm layer
    edit('documentation/handoff.md', '\nSee [the guide](no-such-guide.md).\n')  # dead link
    edit('README.md', '\nRun `python experiments/no_such_runner.py`.\n')        # dead path in a how-to
    edit('sweep-launcher.cmd', '\r\ncall "%~dp0tools\\no_such_tool.py"\r\n')   # dead path in a script
    why, orphans, problems = repo.run()
    text = '\n'.join(problems)
    for expected in (
        'experiments/forgotten_probe.py: nothing in the release references it',
        'policies/versions/old_policy.py: was removed in the cleanup',
        'imports traffic.no_such_layer, which is not in the repository',
        'names traffic.sumo_follow:NoSuchClass, but traffic.sumo_follow has no NoSuchClass',
        'documentation/handoff.md: links to no-such-guide.md',
        'README.md: names experiments/no_such_runner.py',
        'sweep-launcher.cmd: names tools\\no_such_tool.py',
    ):
        assert expected in text, f'audit missed: {expected}\n{text}'


def test_every_module_imports():
    """Import every module under the code folders in one fresh interpreter. Modules that need Isaac Sim or a
    desktop (pxr, omni, isaacsim, tkinter, ...) are skipped when those are not installed."""
    script = textwrap.dedent('''
        import importlib, pathlib, sys
        root = pathlib.Path.cwd()
        sys.path.insert(0, str(root))
        OPTIONAL = {'pxr', 'omni', 'isaacsim', 'isaaclab', 'carb', 'warp', 'ovrtx', 'tkinter', '_tkinter'}
        failed = []
        for folder in ('traffic', 'experiments', 'environments', 'policies', 'usd', 'visualization', 'scripts',
                       'tools'):
            for p in sorted((root / folder).rglob('*.py')):
                parts = list(p.relative_to(root).with_suffix('').parts)
                if parts[-1] == '__init__':
                    parts = parts[:-1]
                name = '.'.join(parts)
                try:
                    importlib.import_module(name)
                except ModuleNotFoundError as e:
                    if (e.name or '').split('.')[0] not in OPTIONAL:
                        failed.append(f'{name}: {e!r}')
                except BaseException as e:
                    failed.append(f'{name}: {e!r}')
        print('\\n'.join(failed))
        sys.exit(1 if failed else 0)
    ''')
    run = subprocess.run([sys.executable, '-c', script], cwd=ROOT, capture_output=True, text=True, timeout=600)
    assert run.returncode == 0, run.stdout + run.stderr
