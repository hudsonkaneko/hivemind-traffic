"""Hivemind 3D view launcher: a small desktop window that starts the live Isaac Sim view of the latest release.

It always runs the newest release's hivemind layers (experiments/sumo_sweep.LATEST_ARM) on SUMO's own driver. Choose
the cars, the hivemind share and the map, then press Start. Isaac Sim's log opens in a console window and, about a
minute later, the view opens in its own window ("Live loop test", scripts/live_window.py) with its sliders and camera
buttons. Close that window or the console to stop. The view is a kinematic replay of SUMO, not physics, and writes no
results. Python standard library only (tkinter); the sweep launcher is separate (tools/sweep_launcher). Older
releases, the other scenes and the starting camera are command-line options of scripts/live_isaac_viewer.py.

    python tools/view_launcher/launcher.py                  # open the window
    python tools/view_launcher/launcher.py --print          # print the command for the default choices, then exit
    python tools/view_launcher/launcher.py --print --map standard --cars 1400 --share 80

The window holds no logic of its own: `command()` turns the choices into the exact command, and is what
tests/test_view_launcher.py tests.
"""
from __future__ import annotations

import argparse
import json
import os
import socket
import subprocess
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from experiments import sumo_sweep  # noqa: E402  (standard library only)
from scripts import live_isaac_viewer as V  # noqa: E402  (no Isaac Sim imports at module level)

VIEWER = 'scripts/live_isaac_viewer.py'
LAST = ROOT / 'outputs' / 'live-loop' / 'view-launcher-last.json'     # the choices of the last Start
SWEEP_ACTIVE = ROOT / 'outputs' / 'sumo-sweep' / 'launcher-active.json'  # written by the sweep launcher while it runs
WINDOW_PORT = 47111     # the viewer's --window-port default: a running view holds it and V.PORT

SCENE = 'la-sumo-hive'                            # hivemind on SUMO's own driver: a share of the cars get the layers
VIEW = 'free'                                     # the camera it starts on; the view's own buttons change it
UNIFORM_AV = 'traffic.driver_traits:UniformAV+'   # the sweep's AV type; the live scene sets it itself
RELEASE = sumo_sweep.LATEST_RELEASE
# The latest release's hivemind layers as the sweep's arm names them, without the AV type
BEHAVIOUR = sumo_sweep.ARMS[sumo_sweep.LATEST_ARM].removeprefix(UNIFORM_AV) or 'none'
CARS = (600, 1000, 1400, 2000)
SHARES = (0, 10, 25, 50, 80, 100)
DEFAULTS = dict(cars=600, share=50, city=True, detailed=True)


def release_title(root=ROOT):
    """'hivemind cars merge while moving': the latest release guide's title, without its number and date."""
    try:
        line = (root / 'documentation' / f'release-{RELEASE}.md').read_text(encoding='utf-8').splitlines()[0]
    except (OSError, IndexError):
        return ''
    title = line.lstrip('# ').split(':', 1)[-1].strip()
    return title.rsplit(' (', 1)[0] if title.endswith(')') else title


def isaac_python(root=ROOT):
    """Isaac Sim's Python launcher: `isaac_root` in the checkout's hivemind.local.json, else C:\\isaacsim."""
    try:
        named = json.loads((root / 'hivemind.local.json').read_text(encoding='utf-8')).get('isaac_root')
    except (OSError, ValueError, AttributeError):
        named = None
    base = Path(os.path.expandvars(named)).expanduser() if named else Path(r'C:\isaacsim')
    return base / ('python.bat' if os.name == 'nt' else 'python.sh')


def has_car_models(root=ROOT):
    """The prepared detailed car is a local file, never in the repository (scripts/prepare_traffic_models.py)."""
    return V.simready_vehicle(root).is_file()


def command(choices, isaac=None, out=None):
    """The choices -> (ok, the command as a list, or the reason it cannot run)."""
    c = dict(DEFAULTS, **choices)
    if int(c['cars']) not in CARS:
        return False, f"cars must be one of {', '.join(map(str, CARS))}"
    if not 0 <= float(c['share']) <= 100:
        return False, 'the hivemind share is a percent, 0 to 100'
    args = [str(isaac or isaac_python()), VIEWER, '--scene', SCENE, '--launch-server', '--view', VIEW,
            '--vehicle', 'full' if c['detailed'] else 'proxy', '--road-model', 'city' if c['city'] else 'standard',
            '--total', str(int(c['cars'])), '--share', f"{float(c['share']):g}", '--behaviour', BEHAVIOUR,
            '--out', out or f"outputs/live-loop/view-{time.strftime('%Y%m%d-%H%M%S')}"]
    return True, args


def port_in_use(port, host='127.0.0.1'):
    with socket.socket() as s:
        s.settimeout(.3)
        return s.connect_ex((host, port)) == 0


def start(args):
    """Start the view in its own console window (Windows) from the project folder; returns the process."""
    flags = subprocess.CREATE_NEW_CONSOLE if os.name == 'nt' else 0
    return subprocess.Popen(args, cwd=str(ROOT), creationflags=flags)


def window():
    import tkinter as tk
    from tkinter import ttk

    root = tk.Tk()
    root.title('Hivemind 3D view')
    root.resizable(False, False)
    frame = ttk.Frame(root, padding=14)
    frame.grid(sticky='nsew')
    saved = {}
    try:
        saved = json.loads(LAST.read_text(encoding='utf-8'))
    except (OSError, ValueError):
        pass
    start_with = dict(DEFAULTS, **{k: v for k, v in saved.items() if k in DEFAULTS})
    try:
        start_with['share'] = float(start_with['share'])
        start_with['cars'] = int(start_with['cars']) if int(start_with['cars']) in CARS else DEFAULTS['cars']
    except (TypeError, ValueError):     # a choices file from an older launcher, or edited by hand
        start_with = dict(DEFAULTS)
    cars_found = has_car_models()
    isaac_found = isaac_python().is_file()
    v = dict(cars=tk.StringVar(value=str(start_with['cars'])), share=tk.StringVar(value=f"{start_with['share']:g}"),
             city=tk.BooleanVar(value=start_with['city']),
             detailed=tk.BooleanVar(value=start_with['detailed'] and cars_found),
             isaac=tk.StringVar(value=str(isaac_python())))
    row = 0

    def label(text, r):
        ttk.Label(frame, text=text).grid(row=r, column=0, sticky='w', pady=3, padx=(0, 10))

    ttk.Label(frame, text='Live 3D view (Isaac Sim)', font=('Segoe UI', 13, 'bold')).grid(row=row, column=0,
                                                                                        columnspan=2, sticky='w')
    row += 1
    title = release_title()
    ttk.Label(frame, text=f'Release {RELEASE}' + (f': {title}' if title else '') + ' (the latest)',
              font=('Segoe UI', 10, 'bold')).grid(row=row, column=0, columnspan=2, sticky='w')
    row += 1
    ttk.Label(frame, text='A kinematic replay of SUMO, not physics. Writes no results.',
              foreground='#555').grid(row=row, column=0, columnspan=2, sticky='w', pady=(0, 8))
    row += 1
    label('Cars in the scene', row)
    ttk.Combobox(frame, textvariable=v['cars'], values=[str(c) for c in CARS], state='readonly', width=10).grid(
        row=row, column=1, sticky='w')
    row += 1
    label('Hivemind share, %', row)
    share = ttk.Frame(frame)
    share.grid(row=row, column=1, sticky='w')
    ttk.Combobox(share, textvariable=v['share'], values=[str(s) for s in SHARES], width=10).grid(row=0, column=0)
    ttk.Label(share, text='  the view\'s slider changes it while it runs', foreground='#555').grid(row=0, column=1)
    row += 1
    ttk.Checkbutton(frame, text='City model: textured roads, sky, buildings, sidewalks, trees',
                    variable=v['city']).grid(row=row, column=1, sticky='w', pady=(4, 0))
    row += 1
    detailed = ttk.Checkbutton(frame, text='Detailed car models' + ('' if cars_found else
                                                                    ' (not prepared on this PC: blocks)'),
                               variable=v['detailed'])
    detailed.grid(row=row, column=1, sticky='w')
    if not cars_found:
        detailed.state(['disabled'])
    row += 1
    if not isaac_found:                 # asked for only when it is not where the launcher looks
        label('Isaac Sim Python', row)
        ttk.Entry(frame, textvariable=v['isaac'], width=52).grid(row=row, column=1, sticky='w', pady=(6, 0))
        row += 1
    status = ttk.Label(frame, text='', wraplength=480, justify='left')
    status.grid(row=row, column=0, columnspan=2, sticky='w', pady=(8, 0))
    row += 1
    buttons = ttk.Frame(frame)
    buttons.grid(row=row, column=0, columnspan=2, sticky='e', pady=(10, 0))

    def choices():
        try:
            share = float(v['share'].get())
        except ValueError:
            share = -1.
        return dict(cars=int(v['cars'].get()), share=share, city=v['city'].get(), detailed=v['detailed'].get())

    def refresh(*_):
        notes = []
        if SWEEP_ACTIVE.is_file():
            notes.append('A sweep from the sweep launcher is running. The 3D view slows it (by about a third, '
                         'measured once): better to wait for it to end.')
        if not Path(v['isaac'].get()).is_file():
            notes.append('Isaac Sim was not found at that path: set it above, or `isaac_root` in hivemind.local.json.')
        if not status.cget('text').startswith('Started'):
            status.configure(text='\n'.join(notes), foreground='#a33' if notes else '#000')

    def on_start():
        c = choices()
        ok, args = command(c, isaac=v['isaac'].get())
        if not ok:
            status.configure(text=args, foreground='#a33')
            return
        if not Path(args[0]).is_file():
            status.configure(text=f'Isaac Sim was not found: {args[0]}', foreground='#a33')
            return
        if port_in_use(V.PORT) or port_in_use(WINDOW_PORT):
            status.configure(text='A 3D view is already running on this PC (its ports are in use). Close it first.',
                             foreground='#a33')
            return
        LAST.parent.mkdir(parents=True, exist_ok=True)
        LAST.write_text(json.dumps(c, indent=1), encoding='utf-8')
        proc = start(args)
        status.configure(text=f'Started (process {proc.pid}). Isaac Sim\'s log is in its own console; the view\'s '
                              f'window opens in about a minute. Output: {args[-1]}', foreground='#060')

    def on_copy():
        ok, args = command(choices(), isaac=v['isaac'].get())
        root.clipboard_clear()
        root.clipboard_append(subprocess.list2cmdline(args) if ok else args)
        if not status.cget('text').startswith('Started'):
            status.configure(text='Command copied.' if ok else args, foreground='#000' if ok else '#a33')

    ttk.Button(buttons, text='Copy command', command=on_copy).grid(row=0, column=0, padx=4)
    ttk.Button(buttons, text='Start', command=on_start).grid(row=0, column=1, padx=4)
    for var in v.values():
        var.trace_add('write', refresh)
    refresh()
    root.mainloop()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--print', action='store_true', help='print the command for the choices below, then exit')
    p.add_argument('--cars', type=int, choices=CARS, default=DEFAULTS['cars'])
    p.add_argument('--share', type=float, default=DEFAULTS['share'])
    p.add_argument('--map', choices=('city', 'standard'), default='city' if DEFAULTS['city'] else 'standard',
                   help='city: the textured city model (highway_usd/la_10_110_city); standard: highway_usd/la_10_110')
    p.add_argument('--blocks', action='store_true', help='cars drawn as blocks')
    a = p.parse_args(argv)
    if not a.print:
        window()
        return 0
    ok, args = command(dict(cars=a.cars, share=a.share, city=a.map == 'city', detailed=not a.blocks))
    print(subprocess.list2cmdline(args) if ok else args)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
