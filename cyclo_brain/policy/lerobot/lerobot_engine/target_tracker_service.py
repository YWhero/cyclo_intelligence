"""Loopback product selection API and stamped SAM2 mask publisher."""

from collections import OrderedDict
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
import base64
import json
import logging
import math
import signal
import threading
import time
from uuid import uuid4

import cv2
import numpy as np

from zenoh_ros2_sdk import ROS2Publisher, ROS2Subscriber, get_message_class


logger = logging.getLogger(__name__)
HEAD_TOPIC = '/zed/zed_node/left/image_rect_color/compressed'
MASK_TOPIC = '/tc_act/target_mask/compressed'
ATTEMPT_TOPIC = '/tc_act/target_attempt'
PORT = 7122


class TargetTrackingService:
    def __init__(self):
        self.lock = threading.Lock()
        self.wake = threading.Event()
        self.stop = threading.Event()
        self.frame = None
        self.snapshots = OrderedDict()
        self.pending = None
        self.generation = 0
        self.identity = ''
        self.state = 'idle'
        self.error = None
        self.result = None
        self.published = 0
        self.latency_ms = None
        self.tracking_ms = None
        self.camera_transport_ms = None
        self.score = None
        self.mask_pixels = None
        self.model = None
        self.last_seen = None
        self.mask_publisher = ROS2Publisher(topic=MASK_TOPIC, msg_type='sensor_msgs/msg/CompressedImage')
        self.attempt_publisher = ROS2Publisher(topic=ATTEMPT_TOPIC, msg_type='std_msgs/msg/String')
        self.subscriber = ROS2Subscriber(topic=HEAD_TOPIC, msg_type='sensor_msgs/msg/CompressedImage',
                                        callback=self.receive)
        self.worker = threading.Thread(target=self.run, name='tc-act-mask-tracker', daemon=True)
        self.worker.start()

    def receive(self, message):
        try:
            stamp = int(message.header.stamp.sec) * 1_000_000_000 + int(message.header.stamp.nanosec)
            transport_ms = (time.time_ns() - stamp) / 1_000_000
            if stamp <= 0:
                return
            bgr = cv2.imdecode(np.frombuffer(bytes(message.data), dtype=np.uint8), cv2.IMREAD_COLOR)
            if bgr is None or bgr.shape != (720, 1280, 3):
                raise ValueError('Expected the 1280x720 left head camera')
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            with self.lock:
                if self.frame is None or stamp > self.frame[1]:
                    self.frame = (rgb, stamp, time.monotonic())
                    self.camera_transport_ms = transport_ms
            self.wake.set()
        except Exception as error:
            logger.warning('Head frame rejected: %s', error)

    def status(self):
        with self.lock:
            age = None if self.frame is None else (time.monotonic() - self.frame[2]) * 1000
            return {'available': True, 'state': self.state, 'target_id': self.identity or None,
                    'camera_ready': age is not None and age < 500, 'camera_age_ms': age,
                    'published_frames': self.published, 'latency_ms': self.latency_ms,
                    'model_loaded': self.model is not None, 'error': self.error,
                    'tracking_ms': self.tracking_ms, 'camera_transport_ms': self.camera_transport_ms,
                    'score': self.score, 'mask_pixels': self.mask_pixels,
                    'mask_age_ms': None if self.result is None else (time.time_ns() - self.result[1]) / 1_000_000,
                    'mask_topic': MASK_TOPIC}

    def snapshot(self):
        with self.lock:
            if self.frame is None or time.monotonic() - self.frame[2] > .5:
                raise ValueError('Waiting for a fresh left head camera frame')
            frame = self.result if self.result is not None else (*self.frame[:2], None)
            rgb, stamp, mask = frame
            token = uuid4().hex
            self.snapshots[token] = (rgb, stamp, time.monotonic())
            while len(self.snapshots) > 8:
                self.snapshots.popitem(last=False)
        preview = cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
        if mask is not None:
            preview[mask] = (preview[mask] * .55 + np.asarray([70, 220, 50]) * .45).astype(np.uint8)
            contours, _ = cv2.findContours(mask.astype(np.uint8), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
            cv2.drawContours(preview, contours, -1, (70, 220, 50), 2)
        ok, encoded = cv2.imencode('.jpg', preview, [cv2.IMWRITE_JPEG_QUALITY, 85])
        if not ok:
            raise RuntimeError('Could not encode head camera preview')
        return {'frame_id': token, 'capture_ns': str(stamp), 'width': 1280, 'height': 720,
                'image_base64': base64.b64encode(encoded).decode()}

    def select(self, payload):
        with self.lock:
            frame = self.snapshots.get(payload.get('frame_id'))
            if frame is None or time.monotonic() - frame[2] > 10:
                raise ValueError('Selection frame expired; select on the current preview')
            point, box = payload.get('point'), payload.get('box')
            if (point is None) == (box is None):
                raise ValueError('Provide one foreground point or one product box')
            values = point if point is not None else box
            expected = 2 if point is not None else 4
            if not isinstance(values, list) or len(values) != expected or not all(
                isinstance(v, (int, float)) and math.isfinite(v) for v in values
            ):
                raise ValueError('Invalid selection coordinates')
            if any(v < 0 or v >= (1280 if i % 2 == 0 else 720) for i, v in enumerate(values)):
                raise ValueError('Selection must be inside the head image')
            if box is not None and (box[2] - box[0] < 4 or box[3] - box[1] < 4):
                raise ValueError('Drag a box around one product')
            self.generation += 1
            self.identity = 'tc-' + uuid4().hex
            self.pending = (self.generation, frame[:2], point, box)
            self.state, self.error, self.result = 'selecting', None, None
            self.published, self.last_seen, self.latency_ms = 0, None, None
            identity = self.identity
        self.wake.set()
        return {'target_id': identity, 'state': 'selecting'}

    def clear(self):
        with self.lock:
            self.generation += 1
            self.pending = (self.generation, None, None, None)
            self.identity, self.state, self.error, self.result = '', 'idle', None, None
            self.last_seen = None
        self.wake.set()
        return {'state': 'idle'}

    def publish(self, generation, rgb, stamp, mask, score):
        with self.lock:
            if generation != self.generation or not self.identity:
                return
            visible = bool(mask.any()) and score >= .5
            self.score, self.mask_pixels = score, int(mask.sum())
            if self.last_seen is not None and stamp - self.last_seen > 200_000_000:
                self.state = 'lost'
            if self.state == 'lost':
                visible = False
            age_ms = (time.time_ns() - stamp) / 1_000_000
            fresh = 0 <= age_ms <= 150
            if visible and fresh:
                self.last_seen = stamp
            if not visible:
                mask = np.zeros((720, 1280), dtype=bool)
            if self.state != 'lost':
                self.state = ('tracking' if visible else 'occluded') if fresh else 'lagging'
            identity = self.identity
            self.result = (rgb, stamp, mask)
            self.latency_ms = age_ms
            self.attempt_publisher.publish(data=identity)
            ok, png = cv2.imencode('.png', mask.astype(np.uint8) * 255)
            if not ok:
                raise RuntimeError('Could not encode target mask')
            header = get_message_class('std_msgs/msg/Header')(
                stamp=get_message_class('builtin_interfaces/msg/Time')(
                    sec=stamp // 1_000_000_000, nanosec=stamp % 1_000_000_000),
                frame_id=identity,
            )
            self.mask_publisher.publish(header=header, format='png', data=png.reshape(-1))
            self.latency_ms = (time.time_ns() - stamp) / 1_000_000
            self.published += 1

    def run(self):
        last_stamp = None
        active_generation = None
        while not self.stop.is_set():
            self.wake.wait(.1)
            self.wake.clear()
            try:
                with self.lock:
                    pending, self.pending = self.pending, None
                    frame = self.frame
                    generation, identity = self.generation, self.identity
                if pending is not None:
                    active_generation, seed, point, box = pending
                    self.attempt_publisher.publish(data=identity)
                    if seed is None:
                        last_stamp = None
                        continue
                    if self.model is None:
                        from .target_tracker import StreamingSAM2
                        self.model = StreamingSAM2()
                    rgb, stamp = seed
                    mask, score = self.model.begin(rgb, point=point, box=box)
                    # The selection preview may predate model initialization.
                    # Warm-up frames never become old commands for the robot.
                    if time.time_ns() - stamp <= 150_000_000:
                        self.publish(active_generation, rgb, stamp, mask, score)
                    last_stamp = stamp
                    self.wake.set()
                    continue
                if not identity or active_generation != generation or frame is None:
                    continue
                rgb, stamp, received = frame
                if stamp == last_stamp or time.monotonic() - received > .5:
                    continue
                with self.lock:
                    lost = self.state == 'lost'
                if lost:
                    mask, score = np.zeros((720, 1280), dtype=bool), 0
                else:
                    started = time.perf_counter()
                    mask, score = self.model.track(rgb)
                    with self.lock:
                        self.tracking_ms = (time.perf_counter() - started) * 1000
                self.publish(generation, rgb, stamp, mask, score)
                last_stamp = stamp
            except Exception as error:
                logger.exception('Target tracker failed')
                with self.lock:
                    if generation != self.generation:
                        continue
                    self.error, self.state = str(error), 'error'
                    self.identity, self.result = '', None
                self.attempt_publisher.publish(data='')

    def close(self):
        self.stop.set()
        self.wake.set()
        self.subscriber.close()
        self.worker.join(timeout=10)
        self.attempt_publisher.publish(data='')
        self.mask_publisher.close()
        self.attempt_publisher.close()


def make_handler(service):
    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *args):
            pass

        def respond(self, code, payload):
            data = json.dumps(payload, allow_nan=False).encode()
            self.send_response(code)
            self.send_header('Content-Type', 'application/json')
            self.send_header('Content-Length', str(len(data)))
            self.send_header('Cache-Control', 'no-store')
            self.end_headers()
            self.wfile.write(data)

        def do_GET(self):
            try:
                if self.path == '/status':
                    self.respond(200, service.status())
                elif self.path == '/frame':
                    self.respond(200, service.snapshot())
                else:
                    self.respond(404, {'detail': 'Unknown target tracking endpoint'})
            except (BrokenPipeError, ConnectionResetError):
                pass
            except Exception as error:
                self.respond(503, {'detail': str(error)})

        def do_POST(self):
            try:
                size = int(self.headers.get('Content-Length', '0'))
                if not 0 <= size <= 4096:
                    raise ValueError('Selection request is too large')
                payload = json.loads(self.rfile.read(size) or b'{}')
                if not isinstance(payload, dict):
                    raise ValueError('Expected a selection object')
                if self.path == '/select':
                    self.respond(202, service.select(payload))
                elif self.path == '/clear':
                    self.respond(200, service.clear())
                else:
                    self.respond(404, {'detail': 'Unknown target tracking endpoint'})
            except (ValueError, TypeError) as error:
                self.respond(422, {'detail': str(error)})
            except Exception as error:
                logger.exception('Target selection failed')
                self.respond(500, {'detail': str(error)})

    return Handler


def main():
    logging.basicConfig(level=logging.INFO)
    service = TargetTrackingService()
    server = ThreadingHTTPServer(('127.0.0.1', PORT), make_handler(service))
    def shutdown(*_):
        threading.Thread(target=server.shutdown, daemon=True).start()
    signal.signal(signal.SIGTERM, shutdown)
    signal.signal(signal.SIGINT, shutdown)
    try:
        server.serve_forever()
    finally:
        server.server_close()
        service.close()


if __name__ == '__main__':
    main()
