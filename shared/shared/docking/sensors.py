"""Short-lived ROS subscriptions. Never create a motion publisher while teaching."""

from collections import deque
import math
import os
import time

import cv2
import numpy as np
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, CompressedImage, LaserScan
from tf2_ros import Buffer, TransformException, TransformListener

from .geometry import check, line_candidates


def stamp(msg):
    return msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9


def stopped(odom):
    t = odom.twist.twist
    return math.hypot(t.linear.x, t.linear.y) < 0.008 and abs(t.angular.z) < 0.015


def matrix(transform):
    q = transform.rotation
    a = np.array([q.x, q.y, q.z])
    check(abs(a @ a + q.w * q.w - 1) < 0.001, 'Invalid TF rotation')
    skew = np.array([[0, -q.z, q.y], [q.z, 0, -q.x], [-q.y, q.x, 0]])
    m = np.eye(4)
    m[:3, :3] += 2 * (q.w * skew + skew @ skew)
    p = transform.translation
    m[:3, 3] = [p.x, p.y, p.z]
    check(np.isfinite(m).all(), 'Invalid transform')
    return m


class Sensors:
    def __init__(self, node, kind, teaching=False):
        self.node, self.kind = node, kind
        self.stereo = teaching and kind == 'VisionDock'
        self.base = os.getenv('CYCLO_DOCK_BASE', 'base_link')
        self.buffer = Buffer()
        self.listener = TransformListener(self.buffer, node)
        self.subs = []
        self.samples = {}
        try:
            self.subscribe('odom', Odometry, '/odom')
            # Both motion actions still need the scan for collision checks.
            if not self.stereo:
                self.subscribe('scan', LaserScan, '/scan')
            if kind == 'VisionDock':
                for side in ['left', 'right'] if self.stereo else ['left']:
                    prefix = '/zed/zed_node/' + side
                    self.subscribe(side, CompressedImage, prefix + '/image_rect_color/compressed')
                    self.subscribe(side + '_info', CameraInfo, prefix + '/camera_info')
        except Exception:
            self.close()
            raise

    def subscribe(self, key, cls, topic):
        queue = self.samples[key] = deque(maxlen=6)
        self.subs.append(
            self.node.create_subscription(
                cls, topic, lambda msg: queue.append(msg), qos_profile_sensor_data
            )
        )

    def close(self):
        for sub in self.subs:
            self.node.destroy_subscription(sub)
        self.listener.unregister()

    def now(self):
        return self.node.get_clock().now().nanoseconds * 1e-9

    def recent(self, key, age=0.5):
        values = tuple(self.samples[key])
        check(values and -0.03 <= self.now() - stamp(values[-1]) <= age, 'Missing or stale ' + key)
        return values[-1]

    def tf(self, msg):
        try:
            t = self.buffer.lookup_transform(
                self.base, msg.header.frame_id, Time.from_msg(msg.header.stamp)
            )
        except TransformException as exc:
            raise ValueError('Waiting for exact-time TF') from exc
        return matrix(t.transform)

    def scan(self):
        msg = self.recent('scan', 0.35)
        t = self.tf(msg)
        r = np.array(msg.ranges)
        a = msg.angle_min + np.arange(len(r)) * msg.angle_increment
        good = np.isfinite(r) & (r > max(0.02, msg.range_min)) & (r <= msg.range_max)
        xy = np.c_[np.cos(a[good]), np.sin(a[good])] * r[good, None]
        check(len(xy) >= 15, 'Insufficient scan coverage')
        return msg, xy @ t[:2, :2].T + t[:2, 3]

    def frame(self, scan=None):
        if self.kind == 'LidarDock':
            msg, points = self.scan() if scan is None else scan
            return dict(
                kind=self.kind, stamp=stamp(msg), points=points, lines=line_candidates(points)
            )
        self.recent('left')
        # A delayed transform must not force use of the latest untransformable image.
        for left in reversed(tuple(self.samples['left'])):
            if self.now() - stamp(left) > 0.5:
                break
            if self.stereo:
                right = next(
                    (
                        m
                        for m in reversed(tuple(self.samples['right']))
                        if abs(stamp(m) - stamp(left)) < 0.006
                    ),
                    None,
                )
                if right is None:
                    continue
            try:
                base = self.tf(left)
            except ValueError:
                continue
            info = self.recent('left_info', 2.0)
            check(info.header.frame_id == left.header.frame_id, 'Left camera frame mismatch')
            rect = np.array(info.r).reshape(3, 3)
            check(
                np.allclose(rect @ rect.T, np.eye(3), atol=1e-4) and np.linalg.det(rect) > 0,
                'Invalid rectification matrix',
            )
            k = np.array(info.p).reshape(3, 4)[:, :3].copy()
            check(k[0, 0] > 0 and k[1, 1] > 0 and np.isfinite(k).all(), 'Invalid camera matrix')
            base[:3, :3] = base[:3, :3] @ rect.T

            def decode(msg, info=info):
                img = cv2.imdecode(np.frombuffer(msg.data, np.uint8), cv2.IMREAD_GRAYSCALE)
                check(
                    img is not None and img.shape == (info.height, info.width),
                    'Image size mismatch',
                )
                return img

            result = dict(
                kind=self.kind, stamp=stamp(left), base_camera=base, K=k, left=decode(left)
            )
            if self.stereo:
                ri = self.recent('right_info', 2.0)
                check(
                    ri.header.frame_id == right.header.frame_id
                    and np.allclose(np.array(ri.p).reshape(3, 4)[:, :3], k, atol=1.0),
                    'Right calibration mismatch',
                )
                result.update(right=decode(right), baseline=-ri.p[3] / ri.p[0])
            return result
        raise ValueError('Waiting for calibrated stereo / exact-time TF')


def capture(kind, count=1):
    """Isolated executor for the supervisor. No listener remains after the request."""
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor

    ctx = Context()
    rclpy.init(args=[], context=ctx)
    node = rclpy.create_node('dock_teach_' + str(os.getpid()), context=ctx)
    executor = SingleThreadedExecutor(context=ctx)
    executor.add_node(node)
    try:
        data = Sensors(node, kind, teaching=True)
        frames, reason, still = [], 'Waiting for sensors', None
        end = time.monotonic() + 6
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.025)
            try:
                odom = data.recent('odom', 0.3)
                if not stopped(odom):
                    still = None
                    frames.clear()
                    raise ValueError('Stop the robot before teaching')
                if still is None:
                    still = stamp(odom)
                if stamp(odom) - still < 0.3:
                    continue
                key = 'left' if kind == 'VisionDock' else 'scan'
                if frames and stamp(data.recent(key)) - frames[-1]['stamp'] < 0.09:
                    continue
                f = data.frame()
                if f['stamp'] < still + 0.2 or (frames and f['stamp'] - frames[-1]['stamp'] < 0.08):
                    continue
                frames.append(f)
                if len(frames) == count:
                    return frames
            except ValueError as exc:
                if 'odom' in str(exc):
                    still = None
                    frames.clear()
                reason = str(exc)
        raise ValueError(reason)
    finally:
        executor.shutdown()
        node.destroy_node()
        ctx.try_shutdown()
