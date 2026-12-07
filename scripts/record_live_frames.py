"""Save the live viewer's rendered frames to disk, for a recording of the app as it runs.

    python scripts/record_live_frames.py OUT_DIR [--port 47111] [--wait 600]

Connects to the viewer's window port exactly as scripts/live_window.py does (4-byte length + JSON header, 4-byte length
+ JPEG) and writes each frame as OUT_DIR/NNNNNN.jpg, with one line per frame in OUT_DIR/frames.jsonl: the frame number,
its arrival time in seconds and the viewer's stats text (which holds the simulated time, the speed against real time
and the view). Start the viewer with `--no-window-process` so that this is the only client, and give it `--test @FILE`
for the views. It ends when the viewer closes the link. Nothing of the desktop is captured.

The frames arrive at the renderer's rate while the simulation may run slower than real time, so a video at real time
picks, for each video frame, the saved frame whose simulated time fits (documentation/live-traffic-level-v01.md,
section 4).
"""
from __future__ import annotations

import argparse
import json
import socket
import struct
import time
from pathlib import Path


def _exact(sock, size):
    data = b''
    while len(data) < size:
        chunk = sock.recv(size - len(data))
        if not chunk:
            return None
        data += chunk
    return data


def record(out, port=47111, wait=600.):
    """Frames written. Waits up to `wait` seconds for the viewer's port."""
    out = Path(out)
    out.mkdir(parents=True, exist_ok=True)
    sock, deadline = None, time.time() + wait
    while sock is None and time.time() < deadline:
        try:
            sock = socket.create_connection(('127.0.0.1', port), timeout=2.)
        except OSError:
            time.sleep(.5)
    if sock is None:
        raise SystemExit(f'no viewer on port {port}')
    sock.settimeout(None)
    count, start = 0, time.perf_counter()
    with open(out / 'frames.jsonl', 'w', encoding='utf-8', newline='\n') as log:
        try:
            while True:
                head = _exact(sock, 4)
                header = None if head is None else _exact(sock, struct.unpack('>I', head)[0])
                size = None if header is None else _exact(sock, 4)
                jpeg = None if size is None else _exact(sock, struct.unpack('>I', size)[0])
                if jpeg is None:
                    break
                (out / f'{count:06d}.jpg').write_bytes(jpeg)
                log.write(json.dumps(dict(n=count, t=round(time.perf_counter() - start, 3),
                                          stats=json.loads(header).get('stats'))) + '\n')
                log.flush()
                count += 1
        except OSError:
            pass
    return count


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument('out')
    parser.add_argument('--port', type=int, default=47111)
    parser.add_argument('--wait', type=float, default=600.)
    args = parser.parse_args()
    print('frames', record(args.out, args.port, args.wait))
