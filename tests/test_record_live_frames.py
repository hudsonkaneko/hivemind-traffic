"""scripts/record_live_frames.py: the viewer's window frames saved to disk for a recording."""
import importlib.util
import json
import socket
import struct
import threading
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def _recorder():
    spec = importlib.util.spec_from_file_location('record_live_frames', ROOT / 'scripts' / 'record_live_frames.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_the_recorder_saves_each_frame_with_its_stats_and_ends_when_the_viewer_closes(tmp_path):
    server = socket.socket()
    server.bind(('127.0.0.1', 0))
    server.listen(1)
    port = server.getsockname()[1]
    sent = [(dict(stats=f'Sim time {i / 10:.1f} s'), b'\xff\xd8frame%d\xff\xd9' % i) for i in range(3)]

    def viewer():
        client, _ = server.accept()
        for header, jpeg in sent:
            head = json.dumps(header).encode('utf-8')
            client.sendall(struct.pack('>I', len(head)) + head + struct.pack('>I', len(jpeg)) + jpeg)
        client.close()

    thread = threading.Thread(target=viewer, daemon=True)
    thread.start()
    count = _recorder().record(tmp_path / 'frames', port=port, wait=10.)
    thread.join(5.)
    server.close()

    assert count == 3
    assert [(tmp_path / 'frames' / f'{i:06d}.jpg').read_bytes() for i in range(3)] == [jpeg for _, jpeg in sent]
    rows = [json.loads(line) for line in (tmp_path / 'frames' / 'frames.jsonl').read_text(encoding='utf-8').splitlines()]
    assert [row['n'] for row in rows] == [0, 1, 2]
    assert [row['stats'] for row in rows] == ['Sim time 0.0 s', 'Sim time 0.1 s', 'Sim time 0.2 s']
    assert all(a['t'] <= b['t'] for a, b in zip(rows, rows[1:]))
