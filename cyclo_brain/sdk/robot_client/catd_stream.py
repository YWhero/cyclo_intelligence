"""Read the SW deployment's single CATD observer from a policy process."""
import json
import os
from pathlib import Path
import socket

import numpy as np

ROOT = Path(os.environ.get('CYCLO_CATD_DIR', '/workspace/catd'))
ENABLED = ROOT / 'enabled'
SOCKET = ROOT / 'observer.sock'


def request(**message):
    try:
        with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
            sock.settimeout(30 if message.get('op') == 'configure' else 3)
            sock.connect(str(SOCKET))
            sock.sendall(json.dumps(message, allow_nan=False).encode() + b'\n')
            with sock.makefile('rb') as stream:
                reply = json.loads(stream.readline(131072))
    except (OSError, ValueError) as exc:
        raise RuntimeError(f"CATD observer unavailable: {exc}") from exc
    if 'error' in reply:
        raise RuntimeError(reply['error'])
    return reply


def read(targets=None, clock='monotonic'):
    """Return (frames, source timestamps) or None when the frontend is off."""
    if not ENABLED.is_file():
        return None
    reply = request(op='read', targets=targets, clock=clock)
    if reply.get('off'):
        return None
    return np.asarray(reply['frames'], dtype=np.float32), reply['stamps']


def policy_start():
    if ENABLED.is_file():
        request(op='start')
