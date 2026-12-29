"""Versioned, immutable teaching records shared by the API and the BT loader."""

from datetime import datetime, timezone
import json
import math
import os
from pathlib import Path
import re
import uuid

import numpy as np

from .geometry import (
    check,
    compose,
    features,
    locate_lines,
    locate_vision,
    rot,
    teach_lines,
    teach_vision,
)

LIMITS = {
    'xy_mm': (10, 3, 30),
    'yaw_deg': (1, 0.2, 3),
    # SG2 rejects each nonzero component below 0.10. Limit travel with time.
    'speed': (0.10, 0.10, 0.10),
    'yaw_rate': (0.10, 0.10, 0.10),
    'settle_s': (0.7, 0.7, 5),
    'x_mm': (0, -100, 100),
    'y_mm': (0, -100, 100),
    'offset_deg': (0, -10, 10),
}
KINDS = ('VisionDock', 'LidarDock')


def settings(values, *, stored=False):
    check(isinstance(values, dict) and not set(values) - LIMITS.keys(), 'Unknown parameters')
    result = {}
    for key, (default, low, high) in LIMITS.items():
        if stored and key in ('speed', 'yaw_rate'):
            # Keep old targets readable for Edit / Copy. Never raise a saved limit.
            low = 0.01 if key == 'speed' else 0.02
            check(key in values, 'Missing saved speed limit')
        value = float(values.get(key, default))
        check(low <= value <= high, f'{key} must be between {low} and {high}')
        result[key] = value
    return result


def teach(kind, frame, selection):
    check(kind in KINDS and frame['kind'] == kind, 'Incorrect sensor')
    model = (teach_vision if kind == 'VisionDock' else teach_lines)(frame, selection)
    target = dict(kind=kind, model=model, settings=settings({}))
    pose, _ = locate(target, frame)
    check(np.linalg.norm(pose[:2]) < 0.01 and abs(pose[2]) < 0.018, 'Reference did not converge')
    return target


def add_approach(target, frame, selection):
    check(target['kind'] == frame['kind'] == 'VisionDock', 'Vision approach only')
    # Register the overlap against the original goal, never against another approach.
    pose, _ = locate_vision(target['model'], frame)
    check(
        0.04 < np.linalg.norm(pose[:2]) < 0.45 and abs(pose[2]) < 0.4,
        'Move to a visible approach view 4–45 cm from the taught position',
    )
    model = teach_vision(frame, selection)
    xyz = np.asarray(model['xyz'])
    xyz[:, :2] = (xyz[:, :2] - pose[:2]) @ rot(pose[2])
    model['xyz'] = xyz.tolist()
    target['approach'] = model


def locate(target, frame, allow_approach=True):
    check(frame['kind'] == target['kind'], 'Incorrect sensor')
    if target['kind'] == 'VisionDock':
        observed = features(frame['left'])
        try:
            pose, quality = locate_vision(target['model'], frame, observed)
        except ValueError:
            if not allow_approach or 'approach' not in target:
                raise
            pose, quality = locate_vision(target['approach'], frame, observed)
            quality['approach'] = True
    else:
        pose, quality = locate_lines(target['model'], frame)
    s = target['settings']
    pose = compose(pose, [s['x_mm'] / 1000, s['y_mm'] / 1000, math.radians(s['offset_deg'])])
    check(
        np.isfinite(pose).all() and np.linalg.norm(pose[:2]) <= 0.50 and abs(pose[2]) < 0.45,
        'Outside docking envelope (50 cm / 25.8 degrees)',
    )
    return pose, quality


def root():
    return Path(os.getenv('CYCLO_DOCKING_DIR', '/workspace/docking'))


def path(key):
    check(isinstance(key, str) and re.fullmatch('dock_[0-9a-f]{32}', key), 'Invalid target ID')
    return root() / (key + '.json')


def load(key, kind, *, metadata_only=False):
    file = path(key)
    check(file.is_file() and not file.is_symlink(), 'Unknown docking target')
    with file.open('rb') as stream:
        header = stream.readline(4096) if metadata_only else b''
        if header.endswith(b',\n'):
            data = json.loads(header[:-2] + b'}')
        else:
            # Original single-line records remain readable.
            stream.seek(0)
            data = json.load(stream)
    check(
        isinstance(data, dict)
        and kind in KINDS
        and data['kind'] == kind
        and data['id'] == key
        and data['schema'] == 1,
        'Docking sensor or version mismatch',
    )
    data['settings'] = settings(data['settings'], stored=True)
    return data


def save(target, name):
    name = name.strip()
    check(0 < len(name) <= 64 and name.isprintable(), 'Enter a target name (1–64 characters)')
    key = 'dock_' + uuid.uuid4().hex
    metadata = dict(
        id=key,
        schema=1,
        name=name,
        kind=target['kind'],
        settings=settings(target['settings']),
        created=datetime.now(timezone.utc).isoformat(),
    )
    payload = {k: v for k, v in target.items() if k not in metadata}
    check('model' in payload, 'Missing docking model')
    root().mkdir(parents=True, exist_ok=True)
    dest = path(key)
    temp = dest.with_suffix('.tmp')
    try:
        # Keep one atomic JSON document, with the small catalog fields on line one.
        with temp.open('w', encoding='utf-8') as stream:
            stream.write(json.dumps(metadata, allow_nan=False)[:-1] + ',\n')
            stream.write(json.dumps(payload, allow_nan=False, separators=(',', ':'))[1:])
        temp.replace(dest)
    finally:
        temp.unlink(missing_ok=True)
    return {**metadata, **payload}
