"""Live loop test, desktop window: shows Isaac Sim's rendered frames and holds the sliders.

Isaac Sim's own window crashes on this workstation (December 3, 2026: an access violation in NVIDIA's shader
compiler about ten seconds after the window opens, with an empty stage and with the stock isaac-sim.bat too; driver
621.01, Isaac Sim 6.0.1-rc.7), while headless Isaac Sim renders cleanly. So with `--window desktop`
scripts/live_isaac_viewer.py renders headless, captures each rendered frame and sends it here as a JPEG; this window
(plain Tk, the traffic venv's Python) shows it and sends the sliders and buttons back. Every frame shown is Isaac Sim's
RTX render of the USD stage; nothing is drawn here but the controls.

Messages from the viewer: 4-byte length + JSON header (stats text, share text, values), 4-byte length + JPEG.
Messages to the viewer: 4-byte length + JSON, dict(cmd=..., value=...).

Free camera (the button "Free camera"): drag with the left mouse button over the image to look around, W/A/S/D to
move along the view, Q/E (or Ctrl/Space) down and up, Shift four times as fast, the mouse wheel over the image to
change the speed. This window only reports what is held and dragged (scripts/free_camera.py, `FlyInput`); the viewer
moves the camera. The line "Window: N frames/s" is the rate at which frames are shown here.
"""
from __future__ import annotations

import argparse
import io
import json
import queue
import socket
import struct
import sys
import threading
import time
import tkinter as tk
from pathlib import Path

from PIL import Image, ImageTk

ROOT = Path(__file__).resolve().parents[1]
if str(ROOT) not in sys.path:
    sys.path.insert(0, str(ROOT))
from scripts.free_camera import FlyInput, FrameRate  # noqa: E402

FLY_HINT = ('Free camera: drag on the image to look, W A S D to move, Q / E down / up, Shift fast, '
            'mouse wheel for speed')


def _exact(sock, size):
    out = b''
    while len(out) < size:
        chunk = sock.recv(size - len(out))
        if not chunk:
            return None
        out += chunk
    return out


class Window:
    def __init__(self, args):
        self.args, self.frames, self.sock, self.alive = args, queue.Queue(maxsize=2), None, True
        self.pending_shot, self.touched, self.synced, self.echo = None, 0., {}, {}
        self.fly, self.rate, self.view = FlyInput(), FrameRate(), None
        # the sandbox (one run of the whole LA model): the policy's share is of every car, in steps of SHARE_STEP
        sandbox = self.sandbox = getattr(args, 'scene', None) in ('la-sandbox', 'la-integrated',
                                                                         'la-sumo-hive')
        root = self.root = tk.Tk()
        root.title('LA sandbox - Isaac Sim render (SUMO + hive-mind policy)' if sandbox else
                   'Live loop test - Isaac Sim render (I-110, SUMO + hive-mind policy)')
        root.configure(bg='#1d1f22')
        self.image = tk.Label(root, bg='black', width=args.width, height=args.height)
        self.image.grid(row=0, column=0, rowspan=2, sticky='nsew')
        side = tk.Frame(root, bg='#1d1f22', padx=10, pady=8)
        side.grid(row=0, column=1, sticky='n')
        fg, font = '#e8e8e8', ('Segoe UI', 10)
        tk.Label(side, text='Cars in the scene', fg=fg, bg='#1d1f22', font=('Segoe UI', 11, 'bold')).pack(anchor='w')
        tk.Label(side, text='a change starts a new scene' if sandbox else 'SUMO adds or removes cars at once',
                 fg='#9aa0a6', bg='#1d1f22', font=font).pack(anchor='w')
        self.total = tk.Scale(side, from_=10, to=args.max_total, orient='horizontal', length=300, fg=fg,
                              bg='#1d1f22', highlightthickness=0, troughcolor='#3a3d42',
                              command=lambda v: self._slid('total', v))
        self.total.set(args.total)
        self.total.pack(anchor='w')
        tk.Label(side, text='Cars the policy drives', fg=fg, bg='#1d1f22', font=('Segoe UI', 11, 'bold')).pack(anchor='w', pady=(8, 0))
        most = args.max_total if sandbox else 24
        tk.Label(side, text=f'0-{most}; ' + ('changes the share in the running scene' if args.scene == 'la-sumo-hive'
                                              else 'a change starts a new scene'), fg='#9aa0a6', bg='#1d1f22',
                 font=font).pack(anchor='w')
        self.ours = tk.Scale(side, from_=0, to=most, orient='horizontal', length=300, fg=fg, bg='#1d1f22',
                             highlightthickness=0, troughcolor='#3a3d42',
                             command=lambda v: self._slid('ours', v))
        self.ours.set(args.ours)
        self.ours.pack(anchor='w')
        tk.Label(side, text='Policy cars: share of all cars (%)' if sandbox else
                 'Policy share of the section it drives (%)', fg=fg, bg='#1d1f22',
                 font=('Segoe UI', 11, 'bold')).pack(anchor='w', pady=(8, 0))
        tk.Label(side, text=(SUMO_HIVE_SHARE_HINT if args.scene == 'la-sumo-hive' else SANDBOX_SHARE_HINT) if sandbox else
                 'same cars on the section, the policy takes over a share; at most 24 policy cars; a change starts a new scene',
                 fg='#9aa0a6', bg='#1d1f22', font=font, justify='left', wraplength=300).pack(anchor='w')
        self.share_pct = tk.Scale(side, from_=0, to=100, resolution=SHARE_STEP if sandbox else 1,
                                  tickinterval=50 if sandbox else 0, orient='horizontal', length=300, fg=fg,
                                  bg='#1d1f22', highlightthickness=0, troughcolor='#3a3d42',
                                  command=lambda v: self._slid('share', v))
        self.share_pct.pack(anchor='w')
        self.share = tk.Label(side, text='', fg='#ff8a3d', bg='#1d1f22', font=('Segoe UI', 10, 'bold'))
        self.share.pack(anchor='w', pady=(4, 8))
        rows = (('New scene', dict(cmd='restart')), ('Pause / resume', dict(cmd='pause')),
                ('Car detail: full / proxy', dict(cmd='detail')), ('Lone-car dots: on / off', dict(cmd='dots')))
        for text, message in rows:
            tk.Button(side, text=text, width=30, command=lambda m=message: self.send(**m)).pack(anchor='w', pady=2)
        views = tk.Frame(side, bg='#1d1f22')
        views.pack(anchor='w', pady=(8, 0))
        for i, (text, name) in enumerate((('Overview', 'overview'), ('Merge', 'merge'),
                                          ('Follow policy car', 'follow'), ('Chase', 'chase'))):
            tk.Button(views, text=text, width=14, command=lambda n=name: self.send(cmd='view', value=n)).grid(
                row=i // 2, column=i % 2, padx=1, pady=1)
        tk.Button(views, text='Free camera', width=30, command=self._free).grid(row=2, column=0, columnspan=2,
                                                                                padx=1, pady=1)
        tk.Label(side, text=FLY_HINT, fg='#9aa0a6', bg='#1d1f22', font=font, justify='left',
                 wraplength=300).pack(anchor='w', pady=(4, 0))
        self.rate_label = tk.Label(side, text='Window: - frames/s', fg='#9aa0a6', bg='#1d1f22', font=('Consolas', 9))
        self.rate_label.pack(anchor='w', pady=(4, 0))
        self.stats = tk.Label(side, text='waiting for Isaac Sim...', fg=fg, bg='#1d1f22', font=('Consolas', 9),
                              justify='left', wraplength=320)
        self.stats.pack(anchor='w', pady=(10, 0))
        root.protocol('WM_DELETE_WINDOW', self.close)
        # the free camera's input: keys anywhere in the window, the mouse over the image
        root.bind('<KeyPress>', lambda e: self._key(e.keysym, True))
        root.bind('<KeyRelease>', lambda e: self._key(e.keysym, False))
        root.bind('<FocusOut>', lambda e: root.after(50, self._focus_check))
        root.bind('<MouseWheel>', self._wheel)
        self.image.bind('<ButtonPress-1>', self._press)
        self.image.bind('<B1-Motion>', lambda e: self.fly.drag(e.x, e.y))
        self.image.bind('<ButtonRelease-1>', lambda e: self.fly.drag_end())
        threading.Thread(target=self._receive, daemon=True).start()
        self.shown, self.started, self.photo = 0, time.perf_counter(), None
        root.after(15, self._draw)
        root.after(15, self._fly_tick)
        root.after(500, self._rate_tick)

    # --- the free camera: what is held and dragged goes to the viewer, which moves the camera ---
    def _free(self):
        self.send(cmd='view', value='free')
        self.image.focus_set()

    def _key(self, keysym, down):
        if self.fly.key(keysym, down):
            self._fly_send()

    def _focus_check(self):
        """Keys are let go when the window loses the keyboard (their release would never arrive here), not when
        the focus only moves between the image and a slider."""
        if not self.alive:
            return
        try:
            away = self.root.focus_displayof() is None
        except (KeyError, tk.TclError):
            away = True
        if away:
            self._let_go()

    def _let_go(self):
        self.fly.release_all()
        self._fly_send()

    def _press(self, event):
        self.image.focus_set()
        self.fly.drag_start(event.x, event.y)

    def _wheel(self, event):
        if self.root.winfo_containing(event.x_root, event.y_root) is self.image:
            self.fly.wheel(event.delta)

    def _fly_send(self):
        message = self.fly.message(time.perf_counter())
        if message is not None:
            self.send(**message)

    def _fly_tick(self):
        """Mouse moves are sent at most every 15 ms; held keys are repeated (FlyInput's heartbeat)."""
        if not self.alive:
            return
        self._fly_send()
        self.root.after(15, self._fly_tick)

    def _rate_tick(self):
        if not self.alive:
            return
        self.rate_label.configure(text=self.rate_text(time.perf_counter()))
        self.root.after(500, self._rate_tick)

    def rate_text(self, now):
        return f'Window: {self.rate.value(now):.1f} frames/s'

    def _slid(self, key, value):
        value = int(float(value))
        echo = self.echo.pop(key, None)
        if getattr(self, 'syncing', False) or self.synced.get(key) == value:
            return                              # Tk calls this after a set() made to follow the viewer too
        if echo is not None and echo[0] == value and time.perf_counter() - echo[1] < 1.5:
            return                              # ...also where the slider stands on a step beside the scene's value
        self.touched = time.perf_counter()
        self.send(cmd='slider', key=key, value=int(value))

    def _receive(self):
        while self.alive:
            try:
                sock = socket.create_connection(('127.0.0.1', self.args.port), timeout=2.)
            except OSError:
                time.sleep(.5)
                continue
            sock.settimeout(None)
            self.sock = sock
            try:
                while self.alive:
                    head = _exact(sock, 4)
                    header = None if head is None else _exact(sock, struct.unpack('>I', head)[0])
                    size = None if header is None else _exact(sock, 4)
                    jpeg = None if size is None else _exact(sock, struct.unpack('>I', size)[0])
                    if jpeg is None:
                        break
                    if self.frames.full():
                        try:
                            self.frames.get_nowait()
                        except queue.Empty:
                            pass
                    header = json.loads(header)
                    if header.get('shot'):
                        self.pending_shot = header['shot']      # kept even if this frame is dropped
                    self.frames.put((header, jpeg))
            except OSError:
                pass
            self.sock = None
            if self.args.exit_with_viewer:
                self.alive = False
                self.root.after(0, self.root.destroy)
                return

    def send(self, **message):
        sock = self.sock
        if sock is None:
            return
        data = json.dumps(message).encode()
        try:
            sock.sendall(struct.pack('>I', len(data)) + data)
        except OSError:
            pass

    def _draw(self):
        if not self.alive:
            return
        try:
            header, jpeg = self.frames.get_nowait()
        except queue.Empty:
            header = None
        if header is not None:
            image = Image.open(io.BytesIO(jpeg))
            self.photo = ImageTk.PhotoImage(image)
            self.image.configure(image=self.photo, width=image.width, height=image.height)
            self.stats.configure(text=header.get('stats', ''))
            self.share.configure(text=header.get('share', ''))
            self.shown += 1
            self.rate.tick(time.perf_counter())
            self.view = header.get('view', self.view)
            # the sliders follow the viewer's settings (a scripted move) unless a person moved one in the last 2 s
            if time.perf_counter() - self.touched > 2.:
                for scale, key in ((self.total, 'total'), (self.ours, 'ours'), (self.share_pct, 'share_pct')):
                    if key not in header:
                        continue
                    value = shown = int(header[key])
                    if self.sandbox and key == 'share_pct':
                        shown = share_step(value)       # the slider stands on the step nearest the scene's share
                    name = 'share' if key == 'share_pct' else key           # the key the slider sends
                    self.synced[name] = value
                    if int(scale.get()) != shown:
                        self.syncing = True
                        self.echo[name] = (shown, time.perf_counter())
                        scale.set(shown)
                        self.syncing = False
            if self.pending_shot and self.args.shots:
                name, self.pending_shot = self.pending_shot, None
                self.root.after(300, lambda: self._grab(name))
        self.root.after(10, self._draw)

    def _grab(self, name):
        """Save the whole window as it is on screen: the record that the window shows the render and the controls."""
        from PIL import ImageGrab
        root = self.root
        box = (root.winfo_rootx(), root.winfo_rooty(), root.winfo_rootx() + root.winfo_width(),
               root.winfo_rooty() + root.winfo_height())
        Path(self.args.shots).mkdir(parents=True, exist_ok=True)
        ImageGrab.grab(bbox=box, all_screens=True).save(Path(self.args.shots) / f'{name}.png')

    def close(self):
        self.send(cmd='quit')
        self.alive = False
        self.root.after(200, self.root.destroy)

    def run(self):
        self.root.mainloop()


SHARE_STEP = 10         # the sandbox's share slider: 0 to 100% of all cars in steps of this
# --scene la-sumo-hive (traffic/live_sumo_hive.py): every car is SUMO's, so the share changes in the running scene
SUMO_HIVE_SHARE_HINT = '0 to 100% of all cars in steps of 10; changes in the running scene, within a second'
SANDBOX_SHARE_HINT = ('0 to 100% of all cars in steps of 10; a change starts a new scene (about half a minute at '
                      '2,000 cars). The more policy cars, the slower the scene runs.')


def share_step(percent, step=SHARE_STEP):
    """The slider step nearest a share in percent (the scene's own share need not be on a step: 80 of 2,000)."""
    return int(max(0, min(100, step * round(float(percent) / step))))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    parser.add_argument('--scene', default=None, help="'la-sandbox': the policy's share is of every car")
    parser.add_argument('--port', type=int, default=47111)
    parser.add_argument('--total', type=int, default=80)
    parser.add_argument('--ours', type=int, default=8)
    parser.add_argument('--max-total', type=int, default=250)
    parser.add_argument('--width', type=int, default=1280)
    parser.add_argument('--height', type=int, default=720)
    parser.add_argument('--exit-with-viewer', action='store_true')
    parser.add_argument('--shots', help='folder for window screenshots the viewer asks for')
    Window(parser.parse_args(argv)).run()


if __name__ == '__main__':
    main()
