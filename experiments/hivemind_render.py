"""Showcase renders: the project's replay renderer, run unchanged, with render settings this track sets.

The renderer (scripts/render_i110_merge_replay.py, the main session's file) is not edited. This wrapper starts it
with its own arguments after a `--`, and before that takes three things of its own:

  --updates N        every app update the renderer asks for becomes N, so the picture settles before a frame is
                     saved (the renderer asks for three per recorded pose)
  --set KEY=VALUE    an Isaac Sim setting to set once the app is up (VALUE read as JSON where it parses)
  --dump PREFIX      a settings subtree to write down, to see what the renderer is running with

What was set, the values it replaced and anything dumped go to render-settings.json beside the renderer's own
report, so a film's record says how its frames were drawn. Run it with Isaac Sim's Python from inside the checkout:

  C:/isaacsim/python.bat experiments/hivemind_render.py --updates 4 -- --recording ... --output ... --ffmpeg ...

A film made this way is still a kinematic replay of a SUMO episode: only how each frame is drawn changes.
"""
import argparse
import json
import runpy
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
RENDERER = ROOT / 'scripts' / 'render_i110_merge_replay.py'
RECORD = 'render-settings.json'


def split(argv):
    """This wrapper's own arguments and the renderer's, which follow the first `--`."""
    if '--' not in argv:
        raise SystemExit('usage: hivemind_render.py [--updates N] [--set KEY=VALUE ...] [--dump PREFIX ...] -- <renderer arguments>')
    cut = argv.index('--')
    return argv[:cut], argv[cut + 1:]


def setting(text):
    """One KEY=VALUE as (key, value); the value is read as JSON where it parses, else kept as text."""
    key, mark, raw = text.partition('=')
    if not mark or not key.startswith('/'):
        raise argparse.ArgumentTypeError(f'a setting is /path/to/key=value, not {text!r}')
    try:
        return key, json.loads(raw)
    except json.JSONDecodeError:
        return key, raw


def options(own):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument('--updates', type=int, default=1)
    parser.add_argument('--set', type=setting, action='append', default=[], dest='settings')
    parser.add_argument('--dump', action='append', default=[])
    chosen = parser.parse_args(own)
    if not 1 <= chosen.updates <= 64:
        parser.error('--updates is 1 to 64')
    return chosen


def output_of(rest):
    """The folder the renderer will write, from its own --output argument."""
    if '--output' not in rest or rest.index('--output') + 1 >= len(rest):
        raise SystemExit('the renderer arguments need --output <folder>')
    return Path(rest[rest.index('--output') + 1]).resolve()


def subtree(settings, prefix):
    """A settings subtree as plain data, or the reason it could not be read."""
    try:
        found = settings.get_settings_dictionary(prefix)
        return found.get_dict() if found is not None else settings.get(prefix)
    except Exception as error:  # a missing subtree, or a build without this call
        try:
            return settings.get(prefix)
        except Exception:
            return f'not read: {error!r}'


def patched(original, chosen, out):
    """The renderer's SimulationApp with this wrapper's settings applied once it is up."""

    class App(original):
        def __init__(self, *args, **kwargs):
            super().__init__(*args, **kwargs)
            import carb
            settings = carb.settings.get_settings()
            before = {key: settings.get(key) for key, _ in chosen.settings}
            for key, value in chosen.settings:
                settings.set(key, value)
            record = dict(renderer=str(RENDERER.relative_to(ROOT)).replace('\\', '/'),
                          updates_per_renderer_update=chosen.updates,
                          settings_set={key: value for key, value in chosen.settings}, values_before=before,
                          values_after={key: settings.get(key) for key, _ in chosen.settings},
                          dumped={prefix: subtree(settings, prefix) for prefix in chosen.dump})
            (out / RECORD).write_text(json.dumps(record, indent=2, default=str), encoding='utf-8')

        def update(self):
            for _ in range(chosen.updates):
                super().update()

    return App


def main():
    own, rest = split(sys.argv[1:])
    chosen, out = options(own), output_of(rest)
    import isaacsim
    isaacsim.SimulationApp = patched(isaacsim.SimulationApp, chosen, out)
    sys.argv = [str(RENDERER)] + rest
    runpy.run_path(str(RENDERER), run_name='__main__')


if __name__ == '__main__':
    main()
