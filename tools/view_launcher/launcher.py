"""Hivemind 3D view launcher: a small desktop window that starts the live Isaac Sim view (scripts/live_isaac_viewer.py).

Pick the scene, the cars, the hivemind layers and the map, then press Start. Isaac Sim's log opens in a console window
and, about a minute later, the view opens in its own window ("Live loop test", scripts/live_window.py) with its
sliders and camera buttons. Close that window or the console to stop. The view is a kinematic replay of SUMO, not
physics, and writes no results. Python standard library only (tkinter); the sweep launcher is separate
(tools/sweep_launcher).

    python tools/view_launcher/launcher.py                  # open the window
    python tools/view_launcher/launcher.py --print          # print the command for the default choices, then exit
    python tools/view_launcher/launcher.py --print --map standard --layers v3 --cars 1400 --share 80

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
from scripts import live_isaac_viewer as V  # noqa: E402  (no Isaac Sim imports at module level)

VIEWER = 'scripts/live_isaac_viewer.py'
LAST = ROOT / 'outputs' / 'live-loop' / 'view-launcher-last.json'     # the choices of the last Start
SWEEP_ACTIVE = ROOT / 'outputs' / 'sumo-sweep' / 'launcher-active.json'  # written by the sweep launcher while it runs
WINDOW_PORT = 47111     # the viewer's --window-port default: a running view holds it and V.PORT

SCENES = {
    'la-sumo-hive': 'Hivemind on SUMO: a share of the cars with the release layers',
    'la-sumo': 'SUMO only: every car one of SUMO\'s drivers, no hivemind',
    'la-sandbox': 'Sandbox: the older rule driver, 2,000 cars, 80 policy cars',
}
UNIFORM_AV = 'traffic.driver_traits:UniformAV+'   # the sweep's AV type; the live scene sets it itself
# The hivemind layers of each release, as experiments/sumo_sweep.ARMS names them without the AV type
# (tests/test_view_launcher.py holds the two files together). The live scene ticks them on its hivemind cars.
LAYERS = {
    'v8-own': ('av-v8-own', 'traffic.sumo_follow:TightFollow+traffic.sumo_reroute:RerouteSolo'
                            '+traffic.sumo_chain:ChainFormEase+traffic.sumo_merge:MergePactOwn'
                            '+traffic.sumo_merge:ZipperSlots+traffic.sumo_link:LinkBrakeWish'
                            '+traffic.sumo_room:MergeRoom'),
    'v8-pace': ('av-v8-pace', 'traffic.sumo_follow:TightFollow+traffic.sumo_reroute:RerouteSolo'
                              '+traffic.sumo_chain:ChainFormEase+traffic.sumo_merge:MergePactPace'
                              '+traffic.sumo_merge:ZipperSlots+traffic.sumo_link:LinkBrakeWish'
                              '+traffic.sumo_room:MergeRoom'),
    'v8-ahead': ('av-v8-ahead', 'traffic.sumo_follow:TightFollow+traffic.sumo_reroute:RerouteSolo'
                                '+traffic.sumo_chain:ChainFormEase+traffic.sumo_merge:MergePactAhead'
                                '+traffic.sumo_merge:ZipperSlots+traffic.sumo_link:LinkBrakeWish'
                                '+traffic.sumo_room:MergeRoom'),
    'v8-room': ('av-v8-room', 'traffic.sumo_follow:TightFollow+traffic.sumo_reroute:RerouteSolo'
                              '+traffic.sumo_chain:ChainFormEase+traffic.sumo_merge:MergePactRoom'
                              '+traffic.sumo_merge:ZipperSlots+traffic.sumo_link:LinkBrakeWish'
                              '+traffic.sumo_room:MergeRoom'),
    'v8-next': ('av-v8-next', 'traffic.sumo_follow:TightFollow+traffic.sumo_reroute:RerouteSolo'
                              '+traffic.sumo_chain:ChainFormEase+traffic.sumo_merge:MergePactDropBack'
                              '+traffic.sumo_merge:ZipperSlotsLanes+traffic.sumo_link:LinkBrakeWishShort'
                              '+traffic.sumo_room:MergeRoom'),
    'v8': ('av-v8', 'traffic.sumo_follow:TightFollow+traffic.sumo_reroute:RerouteSolo+traffic.sumo_chain:ChainFormEase'
                    '+traffic.sumo_merge:MergePactAll+traffic.sumo_merge:ZipperSlots+traffic.sumo_link:LinkBrakeWish'
                    '+traffic.sumo_room:MergeRoom'),
    'v7': ('av-v7', 'traffic.sumo_follow:TightFollow+traffic.sumo_reroute:RerouteSolo+traffic.sumo_chain:ChainFormEase'
                    '+traffic.sumo_link:LinkBrakeEase+traffic.sumo_room:MergeRoom'),
    'v6': ('av-v6', 'traffic.sumo_follow:TightFollow+traffic.sumo_reroute:RerouteSolo+traffic.sumo_chain:ChainFormEase'
                    '+traffic.sumo_link:LinkBrakeSmooth+traffic.sumo_room:MergeRoom'),
    'v5': ('av-tight-brake-room', 'traffic.sumo_follow:TightFollow+traffic.sumo_reroute:RerouteSolo'
                                  '+traffic.sumo_chain:ChainFormEase+traffic.sumo_link:LinkBrake'
                                  '+traffic.sumo_room:MergeRoom'),
    'v4': ('av-tight-chain', 'traffic.sumo_follow:TightFollow+traffic.sumo_reroute:RerouteSolo'
                             '+traffic.sumo_chain:ChainFormEase'),
    'v3': ('av-hive', 'traffic.sumo_follow:CloseFollow+traffic.sumo_reroute:RerouteSolo'),
    'none': ('av-off', 'none'),
}
LAYER_LABELS = {'v8-own': "v8 + room + asking ahead + each car's own braking figure (candidate, not a release)",
                'v8-pace': 'v8 + room + asking ahead + keeping pace with a merging car (candidate, not a release)',
                'v8-ahead': 'v8 + room + asking ahead of a lane end (candidate, not a release)',
                'v8-room': 'v8 + room for a regular car that asks (candidate, not a release)',
                'v8-next': 'v8 + five corrections (candidate, not a release)',
                'v8': 'v8: merging while moving (latest release)', 'v7': 'v7: eased let-off',
                'v6': 'v6: slow close-up', 'v5': 'v5: early braking, room',
                'v4': 'v4: tight following in lines', 'v3': 'v3: close following, rerouting',
                'none': 'none: automated cars, no cooperation'}
CARS = (600, 1000, 1400, 2000)
SHARES = (0, 10, 25, 50, 80, 100)
DEFAULTS = dict(scene='la-sumo-hive', layers='v8', cars=600, share=50, city=True, detailed=True, view='free')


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
    if c['scene'] not in SCENES:
        return False, f"unknown scene {c['scene']!r}"
    if c['view'] not in V.VIEWS:
        return False, f"unknown camera {c['view']!r}"
    args = [str(isaac or isaac_python()), VIEWER, '--scene', c['scene'], '--launch-server', '--view', c['view'],
            '--vehicle', 'full' if c['detailed'] else 'proxy', '--road-model', 'city' if c['city'] else 'standard']
    if c['scene'] in ('la-sumo-hive', 'la-sumo'):
        if int(c['cars']) not in CARS:
            return False, f"cars must be one of {', '.join(map(str, CARS))}"
        args += ['--total', str(int(c['cars']))]
    if c['scene'] == 'la-sumo-hive':
        if c['layers'] not in LAYERS:
            return False, f"unknown layers {c['layers']!r}"
        if not 0 <= float(c['share']) <= 100:
            return False, 'the hivemind share is a percent, 0 to 100'
        args += ['--share', f"{float(c['share']):g}", '--behaviour', LAYERS[c['layers']][1]]
    args += ['--out', out or f"outputs/live-loop/view-{time.strftime('%Y%m%d-%H%M%S')}"]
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
    cars_found = has_car_models()
    v = dict(scene=tk.StringVar(value=SCENES[start_with['scene']]),
             layers=tk.StringVar(value=LAYER_LABELS[start_with['layers']]),
             cars=tk.StringVar(value=str(start_with['cars'])), share=tk.StringVar(value=str(start_with['share'])),
             city=tk.BooleanVar(value=start_with['city']),
             detailed=tk.BooleanVar(value=start_with['detailed'] and cars_found),
             view=tk.StringVar(value=start_with['view']), isaac=tk.StringVar(value=str(isaac_python())))
    row = 0

    def label(text, r):
        ttk.Label(frame, text=text).grid(row=r, column=0, sticky='w', pady=3, padx=(0, 10))

    ttk.Label(frame, text='Live 3D view (Isaac Sim)', font=('Segoe UI', 13, 'bold')).grid(row=row, column=0,
                                                                                        columnspan=2, sticky='w')
    row += 1
    ttk.Label(frame, text='A kinematic replay of SUMO, not physics. Writes no results.',
              foreground='#555').grid(row=row, column=0, columnspan=2, sticky='w', pady=(0, 8))
    row += 1
    label('Scene', row)
    scene_box = ttk.Combobox(frame, textvariable=v['scene'], values=list(SCENES.values()), state='readonly', width=58)
    scene_box.grid(row=row, column=1, sticky='w')
    row += 1
    label('Hivemind layers', row)
    layers_box = ttk.Combobox(frame, textvariable=v['layers'], values=list(LAYER_LABELS.values()), state='readonly',
                              width=58)
    layers_box.grid(row=row, column=1, sticky='w')
    row += 1
    label('Cars in the scene', row)
    cars_box = ttk.Combobox(frame, textvariable=v['cars'], values=[str(c) for c in CARS], state='readonly', width=10)
    cars_box.grid(row=row, column=1, sticky='w')
    row += 1
    label('Hivemind share, %', row)
    share_box = ttk.Combobox(frame, textvariable=v['share'], values=[str(s) for s in SHARES], width=10)
    share_box.grid(row=row, column=1, sticky='w')
    row += 1
    ttk.Label(frame, text='(the view\'s own slider changes the share while it runs)', foreground='#555').grid(
        row=row, column=1, sticky='w')
    row += 1
    label('Map', row)
    ttk.Checkbutton(frame, text='City model: textured roads, sky, buildings, sidewalks, trees',
                    variable=v['city']).grid(row=row, column=1, sticky='w')
    row += 1
    label('Cars drawn as', row)
    detailed = ttk.Checkbutton(frame, text='Detailed car models' + ('' if cars_found else
                                                                    ' (not prepared on this PC: blocks)'),
                               variable=v['detailed'])
    detailed.grid(row=row, column=1, sticky='w')
    if not cars_found:
        detailed.state(['disabled'])
    row += 1
    label('Camera at the start', row)
    ttk.Combobox(frame, textvariable=v['view'], values=list(V.VIEWS), state='readonly', width=10).grid(
        row=row, column=1, sticky='w')
    row += 1
    label('Isaac Sim Python', row)
    ttk.Entry(frame, textvariable=v['isaac'], width=60).grid(row=row, column=1, sticky='w')
    row += 1
    ttk.Label(frame, text='Command', foreground='#555').grid(row=row, column=0, sticky='nw', pady=(10, 0))
    text = tk.Text(frame, width=70, height=7, wrap='word', font=('Consolas', 9), relief='solid', borderwidth=1)
    text.grid(row=row, column=1, sticky='w', pady=(10, 0))
    row += 1
    status = ttk.Label(frame, text='', wraplength=560, justify='left')
    status.grid(row=row, column=0, columnspan=2, sticky='w', pady=(8, 0))
    row += 1
    buttons = ttk.Frame(frame)
    buttons.grid(row=row, column=0, columnspan=2, sticky='e', pady=(10, 0))

    def choices():
        scene = next(k for k, t in SCENES.items() if t == v['scene'].get())
        layers = next(k for k, t in LAYER_LABELS.items() if t == v['layers'].get())
        try:
            share = float(v['share'].get())
        except ValueError:
            share = -1.
        return dict(scene=scene, layers=layers, cars=int(v['cars'].get()), share=share, city=v['city'].get(),
                    detailed=v['detailed'].get(), view=v['view'].get())

    def refresh(*_):
        c = choices()
        hive = c['scene'] == 'la-sumo-hive'
        layers_box.state(['!disabled' if hive else 'disabled'])
        share_box.state(['!disabled' if hive else 'disabled'])
        cars_box.state(['!disabled' if c['scene'] != 'la-sandbox' else 'disabled'])
        ok, args = command(c, isaac=v['isaac'].get(), out='outputs/live-loop/view-<time>')
        text.configure(state='normal')
        text.delete('1.0', 'end')
        text.insert('1.0', subprocess.list2cmdline(args) if ok else args)
        text.configure(state='disabled')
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
        root.clipboard_clear()
        root.clipboard_append(text.get('1.0', 'end').strip())

    ttk.Button(buttons, text='Copy command', command=on_copy).grid(row=0, column=0, padx=4)
    ttk.Button(buttons, text='Start', command=on_start).grid(row=0, column=1, padx=4)
    for var in v.values():
        var.trace_add('write', refresh)
    refresh()
    root.mainloop()


def main(argv=None):
    p = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    p.add_argument('--print', action='store_true', help='print the command for the choices below, then exit')
    p.add_argument('--scene', choices=tuple(SCENES), default=DEFAULTS['scene'])
    p.add_argument('--layers', choices=tuple(LAYERS), default=DEFAULTS['layers'])
    p.add_argument('--cars', type=int, choices=CARS, default=DEFAULTS['cars'])
    p.add_argument('--share', type=float, default=DEFAULTS['share'])
    p.add_argument('--map', choices=('city', 'standard'), default='city' if DEFAULTS['city'] else 'standard',
                   help='city: the textured city model (highway_usd/la_10_110_city); standard: highway_usd/la_10_110')
    p.add_argument('--blocks', action='store_true', help='cars drawn as blocks')
    p.add_argument('--view', choices=V.VIEWS, default=DEFAULTS['view'])
    a = p.parse_args(argv)
    if not a.print:
        window()
        return 0
    ok, args = command(dict(scene=a.scene, layers=a.layers, cars=a.cars, share=a.share, city=a.map == 'city',
                            detailed=not a.blocks, view=a.view))
    print(subprocess.list2cmdline(args) if ok else args)
    return 0 if ok else 1


if __name__ == '__main__':
    sys.exit(main())
