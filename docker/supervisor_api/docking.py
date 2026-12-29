"""Read-only sensor acquisition and immutable docking targets. No command endpoints."""

import base64
from functools import wraps
from importlib import import_module, util
import os
from pathlib import Path
import sys
import threading
import time
import uuid

from fastapi import APIRouter, HTTPException

router = APIRouter(prefix='/docking')
_cache = {}
_lock = threading.Lock()


def _lib(name):
    # Like bt_support, load only this package from the checkout, outside the ROS workspace.
    package = 'supervisor_api._docking'
    if package not in sys.modules:
        repo = Path(os.getenv('CYCLO_SUPERVISOR_API_REPO_MOUNT', Path(__file__).resolve().parents[2]))
        spec = util.spec_from_file_location(package, repo / 'shared/shared/docking/__init__.py')
        module = util.module_from_spec(spec)
        spec.loader.exec_module(module)
        sys.modules.setdefault(package, module)
    return import_module(f'{package}.{name}')


def operation(func):
    @wraps(func)
    def guarded(*args, **kwargs):
        if not _lock.acquire(blocking=False):
            raise HTTPException(409, 'Another teaching operation is running')
        try:
            return func(*args, **kwargs)
        except (ValueError, KeyError, IndexError, TypeError, OverflowError) as exc:
            raise HTTPException(422, str(exc)) from exc
        except (ImportError, OSError, RuntimeError) as exc:
            raise HTTPException(503, str(exc)) from exc
        finally:
            _lock.release()

    return guarded


def discard(token):
    entry = _cache.pop(token, None)
    if entry:
        entry[2].cancel()


def expire(token):
    with _lock:
        discard(token)


def put(data):
    while len(_cache) >= 16:
        discard(next(iter(_cache)))
    token = uuid.uuid4().hex
    timer = threading.Timer(900, expire, args=(token,))
    timer.daemon = True
    _cache[token] = (time.monotonic() + 900, data, timer)
    timer.start()
    return token


def get(token, field):
    if token not in _cache or _cache[token][0] < time.monotonic() or field not in _cache[token][1]:
        raise ValueError('Teaching session expired. Capture again')
    return _cache[token][1]


def snapshot(frame):
    if frame['kind'] == 'LidarDock':
        return dict(points=frame['points'].tolist(), lines=frame['lines'], width=800, height=800)
    import cv2

    image = frame['left']
    ok, buf = cv2.imencode('.jpg', image, [cv2.IMWRITE_JPEG_QUALITY, 90])
    if not ok:
        raise ValueError('Preview failed')
    corners = cv2.goodFeaturesToTrack(image, 80, 0.015, 35)
    return dict(
        image='data:image/jpeg;base64,' + base64.b64encode(buf).decode(),
        width=image.shape[1],
        height=image.shape[0],
        corners=[] if corners is None else corners[:, 0].tolist(),
    )


def summary(record):
    return {k: record[k] for k in ('id', 'name', 'kind', 'created', 'settings')}


@router.get('/targets/{kind}')
def catalog(kind: str):
    t = _lib('targets')

    rows = []
    for f in t.root().glob('dock_*.json'):
        if not f.with_suffix('.hidden').exists():
            try:
                rows.append(summary(t.load(f.stem, kind, metadata_only=True)))
            except (KeyError, ValueError, OSError, TypeError):
                continue
    return dict(limits=t.LIMITS, targets=sorted(rows, key=lambda r: r['created'], reverse=True))


@router.post('/{kind}/release')
def release(kind: str, body: dict):
    with _lock:
        for key in ('token', 'capture'):
            if isinstance(body.get(key), str):
                discard(body[key])
    return {'released': True}


@router.post('/{kind}/{op}')
@operation
def command(kind: str, op: str, body: dict):
    import numpy as np

    t = _lib('targets')

    t.check(kind in t.KINDS, 'Unknown sensor')
    if op in ('capture', 'validate'):
        capture = _lib('sensors').capture
    if op == 'capture':
        (frame,) = capture(kind)
        view = snapshot(frame)
        discard(body.get('capture'))
        return dict(token=put(dict(frame=frame)), view=view)
    if op == 'open':
        record = t.load(body['id'], kind)
        return dict(
            token=put(dict(record=record)),
            view=record['view'],
            **summary(record),
            approach='approach' in record,
            selection=record['selection'],
        )
    if op not in ('teach', 'approach', 'validate', 'save'):
        raise ValueError('Unknown docking operation')
    if op != 'teach':
        draft = get(body['token'], 'record')
        record = dict(draft['record'])
        t.check(record['kind'] == kind, 'Incorrect sensor')
    if op in ('teach', 'approach'):
        frame = get(body['capture'], 'frame')['frame']
        if op == 'teach':
            record = t.teach(kind, frame, body['selection'])
            record.update(view=snapshot(frame), selection=body['selection'])
        else:
            t.add_approach(record, frame, body['selection'])
        discard(body.get('token'))
        discard(body['capture'])
        model = record['model' if op == 'teach' else 'approach']
        return dict(token=put(dict(record=record)), pixels=model.get('pixels', []))
    record['settings'] = t.settings(body['settings'])
    if op == 'validate':
        draft.pop('validated', None)
        frames = capture(kind, 4)
        observations = [t.locate(record, f) for f in frames]
        poses = np.array([v[0] for v in observations])
        motion = np.ptp(poses, axis=0)
        s = record['settings']
        xy = float(np.linalg.norm(motion[:2]) * 1000)
        yaw = float(np.degrees(motion[2]))
        stable = xy <= min(10, s['xy_mm']) and yaw <= min(1, s['yaw_deg'])
        draft['validated'] = s if stable else None
        pose = np.median(poses, axis=0)
        return dict(
            stable=bool(stable),
            spread=[xy, yaw],
            error=[pose[0] * 1000, pose[1] * 1000, float(np.degrees(pose[2]))],
            quality=observations[-1][1],
            view=snapshot(frames[-1]),
        )
    t.check(draft.get('validated') == record['settings'], 'Validate the current settings first')
    saved = t.save(record, body['name'])
    discard(body['token'])
    return summary(saved)
