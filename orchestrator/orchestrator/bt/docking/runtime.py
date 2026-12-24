"""ROS transport and lifecycle for local, image-feedback ArUco docking."""
from collections import deque
import json
import math
import threading
import time

import cv2
import numpy as np
from action_msgs.msg import GoalStatusArray
from cv_bridge import CvBridge
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.duration import Duration
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy
from rclpy.time import Time
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import CameraInfo, Image, LaserScan
from std_msgs.msg import String
from tf2_ros import Buffer, TransformListener

from .rectification import DockRectifier
from .diagnostics import DockDiagnostics, feedback_problem
from .feedback import DockTransformListener
from .core import dock_error, velocity, obstacle_in_motion
from .vision import MarkerDetector, transform_pose

_LEASE = threading.Lock()
_IMAGE_LIMIT = .5
_MIN_ANALYSIS_BUDGET = .03
_MAX_ANALYSIS_BUDGET = .12


def stamp_seconds(stamp):
    return stamp.sec + stamp.nanosec * 1e-9


def image_key(frame):
    stamp = frame.header.stamp
    return stamp.sec, stamp.nanosec


class DockRuntime:
    uses_camera = True
    analysis_budget = _MIN_ANALYSIS_BUDGET

    def __init__(self, node, marker_id, marker_size, config, image_topic, camera_info_topic,
                 cmd_vel_topic, scan_topic, odom_topic, base_frame, image_mode="raw", footprint_profile="circle", camera_profile=None):
        self.node, self.config, self.base_frame = node, config, base_frame
        if footprint_profile not in ("circle", "sg2_autonomy_base"):
            raise ValueError("Unknown footprint_profile")
        self.footprint_profile = footprint_profile
        self.detector = MarkerDetector(marker_id, marker_size)
        self.rectifier = DockRectifier(image_mode)
        self.camera_profile = camera_profile
        self.diagnostics = DockDiagnostics(marker_id, config, image_mode)
        self.diagnostics.context.update(marker_size_m=marker_size, image_topic=image_topic,
                                        camera_info_topic=camera_info_topic, base_frame=base_frame,
                                        scan_topic=scan_topic, odom_topic=odom_topic,
                                        footprint_profile=footprint_profile, camera_profile=camera_profile)
        self.bridge = CvBridge()
        self.lock = threading.RLock()
        self.halt, self.paused = threading.Event(), threading.Event()
        self.thread = None
        self.result = None
        self.message = ''
        # Keep a bounded window of camera frames while the head/lift TF catches up.
        self.images = deque(maxlen=10)
        self.updated = threading.Event()
        self.analysis_times = deque(maxlen=8)
        self.info = self.scan = self.odom = self.clock = None
        self.frame_at = self.scan_at = self.odom_at = self.clock_at = 0.
        self.nav_active = False
        self.nav_received = False
        self.last_command = 0.
        self.leased = False
        self.buffer = Buffer(cache_time=Duration(seconds=5))
        self.listener = None if self.uses_camera else TransformListener(self.buffer, node, spin_thread=False)
        self.pub = node.create_publisher(Twist, cmd_vel_topic, 10)
        self.status_pub = node.create_publisher(String, '/bt/aruco_docking/status', 10)
        self.preview_pub = node.create_publisher(Image, '/bt/aruco_docking/debug_image', 1)
        self.group = ReentrantCallbackGroup()
        def sub(cls, topic, callback):
            return node.create_subscription(cls, topic, callback, qos_profile_sensor_data,
                                            callback_group=self.group)
        self.subs = [sub(Image, image_topic, self.on_image), sub(CameraInfo, camera_info_topic, self.on_info),
                     sub(LaserScan, scan_topic, self.on_scan), sub(Odometry, odom_topic, self.on_odom),
                     sub(Clock, '/clock', self.on_clock),
                     node.create_subscription(GoalStatusArray, '/navigate_to_pose/_action/status', self.on_nav,
                                              QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                                              callback_group=self.group)]
        self.watchdog = node.create_timer(.05, self.watch, callback_group=self.group)

    def on_image(self, message):
        with self.lock:
            if self.paused.is_set() or self.halt.is_set():
                return
            stamp = message.header.stamp
            if not (stamp.sec or stamp.nanosec):
                return
            if self.images and stamp == self.images[-1].header.stamp:
                return
            self.frame_at = time.monotonic()
            self.images.append(message)
            self.updated.set()

    def synchronized_image(self, images, previous):
        """Prefer the newest unprocessed image with TF at its acquisition time."""
        self.wait_reason = None
        for frame in sorted(images, key=image_key, reverse=True):
            stamp = frame.header.stamp
            key = (stamp.sec, stamp.nanosec)
            if previous is not None and key <= previous:
                continue
            # TF interprets time zero as "latest", which is unsafe for a moving head.
            if key == (0, 0):
                continue
            age = self.source_age(stamp)
            if not -.05 <= age <= _IMAGE_LIMIT:
                continue
            if age + self.analysis_budget > _IMAGE_LIMIT:
                self.wait_reason = self.wait_reason or 'Insufficient image lifetime for detection'
                break
            if not frame.header.frame_id:
                raise ValueError('Missing camera frame_id')
            if self.buffer.can_transform(self.base_frame, frame.header.frame_id, Time.from_msg(stamp)):
                return frame
            self.wait_reason = 'Waiting for camera TF at image timestamp'
        return None

    def next_image(self, previous):
        deadline = time.monotonic() + .05
        while not self.halt.is_set() and not self.paused.is_set():
            self.updated.clear()
            with self.lock:
                images = tuple(self.images)
            frame = self.synchronized_image(images, previous)
            remaining = deadline - time.monotonic()
            if frame is not None or remaining <= 0:
                return frame
            self.updated.wait(remaining)
        return None

    def on_info(self, message):
        with self.lock: self.info = message

    def on_scan(self, message):
        with self.lock: self.scan, self.scan_at = message, time.monotonic()

    def on_odom(self, message):
        with self.lock: self.odom, self.odom_at = message, time.monotonic()

    def on_clock(self, message):
        with self.lock: self.clock, self.clock_at = stamp_seconds(message.clock), time.monotonic()

    def on_nav(self, message):
        with self.lock:
            self.nav_active = any(s.status in (1,2,3) for s in message.status_list)
            self.nav_received = True

    def source_age(self, stamp):
        seconds = stamp_seconds(stamp)
        # Sim image stamps require a progressing /clock; do not compare to host wall time.
        if self.clock is not None:
            if time.monotonic()-self.clock_at > .5:
                return math.inf
            return self.clock-seconds
        return time.time()-seconds

    def source_fresh(self, stamp):
        return -.05 <= self.source_age(stamp) <= .5

    def publish(self, command):
        # Stop/Pause and velocity publication share this lock: no command after Stop.
        with self.lock:
            if not self.leased:
                return
            if self.halt.is_set() or self.paused.is_set() or self.nav_active:
                command = (0.,0.,0.)
            message = Twist()
            message.linear.x, message.linear.y, message.angular.z = map(float, command)
            self.pub.publish(message)
            self.last_command = time.monotonic()

    def watch(self):
        with self.lock:
            if self.leased and (time.monotonic()-self.last_command > .25
                                or time.monotonic()-self.frame_at > .5 or self.nav_active):
                self.publish((0.,0.,0.))

    def status(self, phase, detail='', error=None):
        payload = dict(marker_id=self.detector.marker_id, phase=phase, detail=detail)
        if error is not None: payload['error'] = list(map(float, error))
        self.status_pub.publish(String(data=json.dumps(payload)))

    def start(self):
        if not _LEASE.acquire(blocking=False):
            raise RuntimeError('Another ArUco docking action owns the base')
        self.leased = True
        try:
            if self.uses_camera:
                self.listener = DockTransformListener(self.buffer, self.node.context, self.updated)
                self.diagnostics.start(self.preview, self.node.get_logger())
            self.thread = threading.Thread(target=self.run, daemon=True)
            self.thread.start()
        except Exception:
            self.thread = None
            self.leased = False
            _LEASE.release()
            raise

    def tf(self, frame, stamp):
        if not frame:
            raise ValueError('Missing sensor frame_id')
        if self.uses_camera:
            if not (stamp.sec or stamp.nanosec):
                raise ValueError('Missing sensor timestamp')
            return self.buffer.lookup_transform(self.base_frame, frame, Time.from_msg(stamp)).transform
        return self.buffer.lookup_transform(self.base_frame, frame, Time.from_msg(stamp),
                                            timeout=Duration(seconds=.12)).transform

    def scan_points(self, scan):
        if not self.source_fresh(scan.header.stamp):
            raise ValueError('Laser scan timestamp is stale')
        transform = self.tf(scan.header.frame_id, scan.header.stamp)
        distances = np.asarray(scan.ranges, dtype=float)
        valid = np.isfinite(distances) & (distances >= scan.range_min) & (distances <= scan.range_max)
        # Infinite returns mean free space; an all-NaN/zero scan is invalid.
        if not np.any(valid) and not np.any(np.isposinf(distances)):
            raise ValueError('No valid laser returns')
        angles = scan.angle_min + np.arange(len(distances))*scan.angle_increment
        from .vision import rotation_matrix
        points = np.vstack((distances[valid]*np.cos(angles[valid]),
                            distances[valid]*np.sin(angles[valid]), np.zeros(valid.sum())))
        p = transform.translation
        points = rotation_matrix(transform.rotation) @ points + np.array([[p.x],[p.y],[p.z]])
        return points[:2].T

    def analyze(self, frame, info, scan):
        started = time.monotonic()
        raw = rectified = intrinsic = None
        details = {'image_stamp_s': stamp_seconds(frame.header.stamp),
                   'frame_id': frame.header.frame_id,
                   'image_age_at_start_s': self.source_age(frame.header.stamp),
                   'analysis_budget_s': self.analysis_budget}
        self.detector.diagnostics = {'reason': 'not_run'}
        try:
            if not -.05 <= details['image_age_at_start_s'] <= _IMAGE_LIMIT - self.analysis_budget:
                raise ValueError('Insufficient image lifetime for detection')
            transform = self.tf(frame.header.frame_id, frame.header.stamp)
            raw = self.bridge.imgmsg_to_cv2(frame, desired_encoding='mono8')
            rectified, intrinsic, optical_from_rectified = self.rectifier.prepare(raw, info)
            if self.camera_profile is not None:
                from .camera import detection_image
                rectified, intrinsic = detection_image(rectified, intrinsic, self.camera_profile)
            details['detection_resolution'] = [rectified.shape[1], rectified.shape[0]]
            result = self.analyze_rectified(frame, info, scan, rectified, intrinsic, optical_from_rectified, transform)
            details.update(error=list(result[0]), command=list(result[1]), settled=bool(result[2]))
            return result
        except Exception as exc:
            details['error_message'] = str(exc)
            raise
        finally:
            elapsed = time.monotonic() - started
            details['analysis_s'] = elapsed
            if self.detector.diagnostics.get('reason') == 'accepted':
                self.analysis_times.append(elapsed)
                self.analysis_budget = min(_MAX_ANALYSIS_BUDGET,
                                           max(_MIN_ANALYSIS_BUDGET, max(self.analysis_times) + .005))
            details['detection'] = self.detector.diagnostics
            self.diagnostics.record(details, raw, rectified, info=info, intrinsic=intrinsic, header=frame.header)

    def analyze_rectified(self, frame, info, scan, gray, intrinsic, optical_from_rectified, transform):
        if (frame.width,frame.height) != (info.width,info.height) or frame.header.frame_id != info.header.frame_id:
            raise ValueError('Image and CameraInfo dimensions/frame do not match')
        if not self.source_fresh(frame.header.stamp):
            raise ValueError('Image timestamp is stale')
        detection = self.detector.detect(gray, intrinsic, np.zeros(5))
        if detection is None:
            detail = self.detector.diagnostics
            raise ValueError(f"Marker {self.detector.marker_id}: {detail['reason']}; "
                             f"detected_ids={detail.get('detected_ids', [])}, "
                             f"min_edge_px={detail.get('min_edge_px')}, rms_px={detail.get('reprojection_rms_px')}")
        position, normal, _, _ = detection
        position = optical_from_rectified @ position
        normal = optical_from_rectified @ normal
        position, normal = transform_pose(transform, position, normal)
        error = dock_error(position, normal, self.config.distance)
        command, settled = velocity(error, self.config)
        self.check_obstacles(scan, command)
        return error, command, settled

    def preview(self, gray, header, corners, error):
        if not self.preview_pub.get_subscription_count():
            return
        preview = cv2.cvtColor(gray, cv2.COLOR_GRAY2BGR)
        cv2.polylines(preview, [np.asarray(corners, dtype=np.int32)], True, (0,255,0), 2)
        cv2.putText(preview, f'ID {self.detector.marker_id}  xy={math.hypot(*error[:2]):.3f}m yaw={error[2]:.3f}',
                    (12,30), cv2.FONT_HERSHEY_SIMPLEX, .6, (0,255,0), 2)
        message = self.bridge.cv2_to_imgmsg(preview, encoding='bgr8'); message.header = header
        self.preview_pub.publish(message)

    def check_obstacles(self, scan, command):
        points = self.scan_points(scan)
        if self.footprint_profile == 'sg2_autonomy_base':
            from .footprint import swept_obstacle
            collision = swept_obstacle(points, command)
            if collision:
                self.diagnostics.record({'blocking_obstacle': collision})
                raise ValueError('Obstacle inside docking clearance: '+json.dumps(collision))
        elif obstacle_in_motion(points, command):
            raise ValueError('Obstacle inside docking clearance')

    def run(self):
        started = time.monotonic()
        last_good, stable_at, stable_count, previous = started, None, 0, None
        last_status = 0.
        self.status('acquiring')
        try:
            while not self.halt.wait(.05):
                now = time.monotonic()
                if self.paused.is_set():
                    self.publish((0.,0.,0.)); started += now-last_loop if 'last_loop' in locals() else 0
                    last_good, stable_at, stable_count, previous = now, None, 0, None
                    last_loop = now
                    continue
                last_loop = now
                if now-started > self.config.timeout:
                    raise TimeoutError('Docking timed out: '+self.message)
                if self.nav_active:
                    raise RuntimeError('Navigation goal active; stop Navigation before docking')
                ages = None
                try:
                    frame = self.next_image(previous)
                    if self.halt.is_set() or self.paused.is_set():
                        continue
                    with self.lock:
                        now = time.monotonic()
                        latest = self.images[-1] if self.images else None
                        info, scan, odom = self.info, self.scan, self.odom
                        ages = [now-self.frame_at, now-self.scan_at, now-self.odom_at]
                    if self.node.count_publishers('/navigate_to_pose/_action/status') and not self.nav_received:
                        raise ValueError('Waiting for latched Navigation status')
                    problem = feedback_problem(latest, info, scan, odom, ages)
                    if problem:
                        raise ValueError('Waiting for fresh docking feedback: ' + problem)
                    if not self.source_fresh(odom.header.stamp):
                        raise ValueError('Odometry timestamp is stale')
                    if frame is None:
                        if self.wait_reason or now-last_good > .25:
                            raise ValueError(self.wait_reason or 'Waiting for a new, fresh camera image')
                        continue
                    previous = image_key(frame)
                    error, command, settled = self.analyze(frame, info, scan)
                    # Never publish a command based on data that became stale during inference.
                    if not self.source_fresh(frame.header.stamp):
                        raise ValueError('Frame expired during detection')
                    if not self.source_fresh(scan.header.stamp) or not self.source_fresh(odom.header.stamp):
                        raise ValueError('Scan or odometry expired during detection')
                    last_good = time.monotonic()
                    self.message = ''
                    self.publish(command)
                    v = odom.twist.twist
                    slow = math.hypot(v.linear.x,v.linear.y) < .025 and abs(v.angular.z) < .025
                    if settled and slow:
                        stable_at = stable_at if stable_at is not None else now
                        stable_count += 1
                        if now-stable_at >= self.config.stable_seconds and stable_count >= 5:
                            self.result, self.message = True, 'Docked and stationary'
                            self.status('succeeded', self.message, error)
                            return
                    else: stable_at, stable_count = None, 0
                    if now-last_status > .25:
                        self.status('settling' if settled else 'docking', error=error); last_status = now
                except Exception as exc:
                    # TF may arrive after the camera callback; retry only until the loss deadline.
                    self.message = str(exc); self.publish((0.,0.,0.)); stable_at, stable_count = None, 0
                    self.diagnostics.record({'feedback_error': self.message, 'sensor_receipt_age_s': ages})
                if now-last_good > self.config.lost_timeout:
                    raise RuntimeError('Docking feedback unavailable: '+self.message)
                if now-last_status > .5:
                    self.status('holding', self.message); last_status = now
        except Exception as exc:
            self.publish((0.,0.,0.))
            self.result, self.message = False, str(exc)
            try:
                self.diagnostics.save_async(self.message, self.node.get_logger())
            except Exception as diagnostic_error:
                self.node.get_logger().error('Diagnostic scheduling failed: '+str(diagnostic_error))
            self.status('failed', self.message)
            self.node.get_logger().error('ArucoDock: '+self.message)
        finally:
            self.publish((0.,0.,0.))
            with self.lock:
                if self.leased: self.leased = False; _LEASE.release()

    def pause(self):
        if self.thread is None or self.result is not None: return
        with self.lock:
            self.paused.set()
            self.images.clear()
            self.updated.set()
            self.publish((0.,0.,0.))
        started = time.monotonic()
        while time.monotonic()-started < 3.:
            with self.lock:
                if self.odom and self.odom_at > started:
                    v = self.odom.twist.twist
                    if math.hypot(v.linear.x,v.linear.y) < .025 and abs(v.angular.z) < .025: return
            if self.halt.wait(.03): break
        raise RuntimeError('Docking pause was not confirmed by odometry')

    def resume(self):
        with self.lock: self.paused.clear()

    def close(self):
        with self.lock: self.halt.set(); self.publish((0.,0.,0.))
        self.updated.set()
        if self.thread: self.thread.join(timeout=3.)
        if self.thread and self.thread.is_alive():
            raise RuntimeError('Docking worker did not stop')
        self.node.destroy_timer(self.watchdog)
        for sub in self.subs: self.node.destroy_subscription(sub)
        if self.uses_camera:
            if self.listener is not None:
                self.listener.close()
            self.diagnostics.close()
        else:
            self.listener.unregister()
        for pub in (self.pub,self.status_pub,self.preview_pub): self.node.destroy_publisher(pub)
