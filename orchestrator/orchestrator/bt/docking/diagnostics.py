"""Bounded diagnostic history; failure artifacts are written off the control thread."""
from collections import deque
from copy import deepcopy
from datetime import datetime, timezone
from pathlib import Path
import json
import os
import threading
import time
import uuid
import cv2


def feedback_problem(frame, info, scan, odom, ages):
    """Name unavailable inputs; a zero receipt time means never received, not old data."""
    problems = []
    for name, message, age in zip(
            ('image', 'CameraInfo', 'scan', 'odometry'),
            (frame, info, scan, odom), (ages[0], None, ages[1], ages[2])):
        if message is None:
            problems.append(f'{name}: never received')
        elif age is not None and age > .5:
            problems.append(f'{name}: last received {age:.3f}s ago (limit 0.500s)')
    return '; '.join(problems)


class DockDiagnostics:
    def __init__(self, marker_id, config, image_mode, root=None):
        self.marker_id = marker_id
        self.context = {'marker_id': marker_id, 'config': vars(config), 'image_mode': image_mode}
        self.events = deque(maxlen=160)
        self.frames = deque(maxlen=32)
        self.last_frame = 0.
        self.pending = deque(maxlen=8)
        self.condition = threading.Condition()
        self.worker = None
        self.stopping = False
        self.root = Path(root or os.environ.get('CYCLO_DOCK_DIAGNOSTICS_DIR',
            '/root/ros2_ws/src/cyclo_intelligence/docker/workspace/logs/aruco_docking'))

    def start(self, preview, logger):
        self.worker = threading.Thread(target=self._consume, args=(preview, logger),
                                       name='dock-outputs', daemon=True)
        self.worker.start()

    def record(self, details, raw=None, rectified=None, *, info=None, intrinsic=None, header=None):
        item = (time.monotonic(), details, raw, rectified, info, intrinsic, header)
        if self.worker is None:
            self._record(*item)
            return
        with self.condition:
            self.pending.append(item)
            self.condition.notify()

    def _consume(self, preview, logger):
        while True:
            with self.condition:
                self.condition.wait_for(lambda: self.pending or self.stopping)
                if not self.pending:
                    return
                item = self.pending.popleft()
                show = not self.pending and not self.stopping
            try:
                self._record(*item, preview=preview if show else None)
            except Exception as exc:
                logger.warning(f'Docking diagnostic output failed: {exc}', throttle_duration_sec=5.)

    def close(self):
        if self.worker is None:
            return
        with self.condition:
            self.stopping = True
            self.condition.notify()
        self.worker.join(timeout=2.)
        if self.worker.is_alive():
            raise RuntimeError('Docking diagnostic worker did not stop')

    def _record(self, now, details, raw, rectified, info, intrinsic, header, preview=None):
        event = deepcopy(details)
        if info is not None:
            event['camera'] = dict(width=info.width, height=info.height,
                                   K=list(info.k), D=list(info.d), R=list(info.r), P=list(info.p))
        if intrinsic is not None:
            event['detection_K'] = intrinsic.tolist()
        event['monotonic_s'] = now
        self.events.append(event)
        if raw is not None and now-self.last_frame >= .2:
            self.last_frame = now
            self.frames.append((event, raw.copy(), None if rectified is None else rectified.copy()))
        if preview is not None and 'command' in event:
            preview(rectified, header, event['detection']['target_corners'], event['error'])

    def save_async(self, failure, logger):
        self.close()
        folder = self.root / (datetime.now(timezone.utc).strftime('%Y%m%dT%H%M%S.%fZ')
                              + f'_marker_{self.marker_id}_' + uuid.uuid4().hex[:6])
        events, frames = list(self.events), list(self.frames)
        def write():
            try:
                self.write(folder, failure, events, frames)
                logger.info('ArucoDock diagnostics saved: '+str(folder))
            except Exception as exc:
                logger.error('ArucoDock diagnostic write failed: '+str(exc))
        threading.Thread(target=write, daemon=True, name='dock-diagnostics').start()
        return folder

    def write(self, folder, failure, events, frames):
        folder.mkdir(parents=True, exist_ok=False)
        def image(path, pixels):
            if not cv2.imwrite(str(path), pixels): raise OSError('Cannot write '+str(path))
        # The BT service can exit before the background thread finishes encoding
        # PNGs. Persist the feedback timeline first, then atomically add images.
        report = dict(self.context, failure=failure, frames=[], events=events)
        path = folder/'report.json'
        path.write_text(json.dumps(report), encoding='utf-8')
        records = []
        for i, (event, raw, rectified) in enumerate(frames):
            stem = f'{i:03d}'
            image(folder/(stem+'_raw.png'), raw)
            row = dict(event, raw_image=stem+'_raw.png')
            if rectified is not None:
                image(folder/(stem+'_rectified.png'), rectified)
                overlay = cv2.cvtColor(rectified, cv2.COLOR_GRAY2BGR)
                import numpy as np
                for corners in event.get('detection', {}).get('detected_corners', []):
                    cv2.polylines(overlay, [np.asarray(corners, dtype=np.int32)], True, (0,255,255), 1)
                reason = event.get('detection', {}).get('reason', 'not_detected')
                cv2.putText(overlay, reason, (5,18), cv2.FONT_HERSHEY_SIMPLEX, .4, (0,0,255), 1)
                image(folder/(stem+'_overlay.png'), overlay)
                row.update(rectified_image=stem+'_rectified.png', overlay_image=stem+'_overlay.png')
            records.append(row)
        report['frames'] = records
        temp = folder/'report.json.tmp'
        temp.write_text(json.dumps(report, indent=2), encoding='utf-8')
        temp.replace(path)
