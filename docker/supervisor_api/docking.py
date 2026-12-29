"""Read-only sensor acquisition and immutable docking targets. No command endpoints."""

import base64
from copy import deepcopy
from functools import wraps
import threading
import time
import uuid

from fastapi import APIRouter, HTTPException

router = APIRouter(prefix='/docking')
_cache = {}
_lock = threading.Lock()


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


def put(data):
    now = time.monotonic()
    for key, (until, _) in list(_cache.items()):
        if until < now:
            del _cache[key]
    while len(_cache) >= 16:
        del _cache[next(iter(_cache))]
    token = uuid.uuid4().hex
    _cache[token] = (now + 900, data)
    return token


def get(token, field):
    if token not in _cache or _cache[token][0] < time.monotonic() or field not in _cache[token][1]:
        raise ValueError('Teaching session expired. Capture again')
    return _cache[token][1]


def snapshot(frame):
    import cv2

    if frame['kind'] == 'LidarDock':
        return dict(points=frame['points'].tolist(), lines=frame['lines'], width=800, height=800)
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
    from shared.docking import targets as t

    rows = []
    for f in t.root().glob('dock_*.json'):
        if not f.with_suffix('.hidden').exists():
            try:
                rows.append(summary(t.load(f.stem, kind)))
            except (KeyError, ValueError, OSError, TypeError):
                continue
    return dict(limits=t.LIMITS, targets=sorted(rows, key=lambda r: r['created'], reverse=True))


@router.post('/{kind}/{op}')
@operation
def command(kind: str, op: str, body: dict):
    import numpy as np
    from shared.docking import targets as t

    t.check(kind in t.KINDS, 'Unknown sensor')
    if op in ('capture', 'validate'):
        from shared.docking.sensors import capture
    if op == 'capture':
        (frame,) = capture(kind)
        return dict(token=put(dict(frame=frame)), view=snapshot(frame))
    if op in ('open', 'archive'):
        record = t.load(body['id'], kind)
        if op == 'archive':
            t.path(record['id']).with_suffix('.hidden').touch()
            return {'archived': True}
        return dict(
            token=put(dict(record=record)),
            view=record['view'],
            **summary(record),
            approach='approach' in record,
            selection=record['selection'],
        )
    if op == 'teach':
        frame = get(body['capture'], 'frame')['frame']
        record = t.teach(kind, frame, body['selection'])
        record.update(view=snapshot(frame), selection=body['selection'])
        return dict(token=put(dict(record=record)), pixels=record['model'].get('pixels', []))
    draft = get(body['token'], 'record')
    record = deepcopy(draft['record'])
    t.check(record['kind'] == kind, 'Incorrect sensor')
    if op == 'approach':
        frame = get(body['capture'], 'frame')['frame']
        t.add_approach(record, frame, body['selection'])
        return dict(token=put(dict(record=record)), pixels=record['approach']['pixels'])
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
    if op == 'save':
        t.check(draft.get('validated') == record['settings'], 'Validate the current settings first')
        return summary(t.save(record, body['name']))
    raise ValueError('Unknown docking operation')
