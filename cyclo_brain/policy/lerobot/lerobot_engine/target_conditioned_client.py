"""Stamped cameras and externally selected target masks for TargetConditioned ACT."""

from collections import OrderedDict
import logging
import time

import cv2
import numpy as np

from robot_client import RobotClient
from zenoh_ros2_sdk import ROS2Subscriber


logger = logging.getLogger(__name__)
TARGET_TOPIC = "/tc_act/target_mask/compressed"
ATTEMPT_TOPIC = "/tc_act/target_attempt"


def capture_ns(message):
    stamp = message.header.stamp
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class TargetConditionedClient(RobotClient):
    def __init__(self, robot_type):
        self._tc_images = {}
        self._tc_targets = OrderedDict()
        self._tc_attempt = None
        super().__init__(robot_type, enable_command_publishers=False, enable_preview_publisher=False)

    def _init_subscriptions(self):
        # This policy consumes two cameras. Avoid decoding unused cameras
        # or decoding each required JPEG twice in the live input callbacks.
        self._config = {**self._config, "cameras": {
            name: config for name, config in self._config.get("cameras", {}).items()
            if name in ("cam_left_head", "cam_right_wrist")
        }}
        super()._init_subscriptions()
        self._subscribers.append(ROS2Subscriber(
            topic=TARGET_TOPIC, msg_type="sensor_msgs/msg/CompressedImage",
            callback=self._update_target,
        ))

        self._subscribers.append(ROS2Subscriber(
            topic=ATTEMPT_TOPIC, msg_type="std_msgs/msg/String", callback=self._update_attempt,
        ))

    @property
    def attempt_id(self):
        with self._lock:
            return self._tc_attempt

    def _update_attempt(self, message):
        identity = str(message.data).strip()
        with self._lock:
            if identity != self._tc_attempt:
                self._tc_attempt = identity
                self._tc_targets.clear()

    def _update_image(self, camera, message):
        received_monotonic = time.monotonic()
        try:
            stamp = capture_ns(message)
            data = np.frombuffer(bytes(message.data), dtype=np.uint8)
            image = cv2.imdecode(data, cv2.IMREAD_COLOR)
            if image is None or stamp <= 0:
                raise ValueError("Camera capture timestamp or JPEG is invalid")
            bgr = image
            image = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            with self._lock:
                self._images[camera] = bgr
                self._image_timestamps[camera] = time.time()
                self._image_received_monotonic[camera] = received_monotonic
                history = self._tc_images.setdefault(camera, OrderedDict())
                history[stamp] = image
                while len(history) > 8:
                    history.popitem(last=False)
        except Exception as error:
            logger.warning("ACT camera input rejected: %s", error)

    def _update_target(self, message):
        try:
            stamp = capture_ns(message)
            identity = str(message.header.frame_id).strip()
            mask = cv2.imdecode(np.frombuffer(bytes(message.data), dtype=np.uint8), cv2.IMREAD_GRAYSCALE)
            if stamp <= 0 or not identity or mask is None or mask.shape != (720, 1280):
                raise ValueError("Target requires an ID, capture stamp and 720x1280 mask")
            if not np.all((mask == 0) | (mask == 1) | (mask == 255)):
                raise ValueError("Target PNG must contain binary values")
            with self._lock:
                if self._tc_attempt is not None and identity != self._tc_attempt:
                    return
                self._tc_targets[stamp] = (identity, mask > 0)
                while len(self._tc_targets) > 8:
                    self._tc_targets.popitem(last=False)
        except Exception as error:
            with self._lock:
                self._tc_targets.clear()
            logger.warning("ACT target rejected: %s", error)

    def observation(self, policy):
        head, wrist = policy.io["camera_order"]
        now = time.time_ns()
        with self._lock:
            heads = self._tc_images.get(head, {})
            common = set(heads).intersection(self._tc_targets)
            if not common:
                raise RuntimeError(f"Waiting for a target mask registered to the head frame on {TARGET_TOPIC}")
            stamp = max(common)
            identity, mask = self._tc_targets[stamp]
            head_rgb = heads[stamp].copy()
            wrists = self._tc_images.get(wrist, {})
            wrist_stamps = [t for t in wrists if t <= now]
            if not wrist_stamps or now - max(wrist_stamps) > 150_000_000:
                raise RuntimeError("Waiting for a current wrist image")
            wrist_rgb = wrists[max(wrist_stamps)].copy()
            names = policy.features["state"]
            positions = self._joint_positions_by_name.copy()
            stamps = self._joint_position_timestamps_by_name.copy()
        measured_names = [name for name in names if name not in ("linear_x", "linear_y", "angular_z")]
        missing = [name for name in measured_names if name not in positions or name not in stamps]
        if missing:
            raise RuntimeError(f"Missing measured ACT joints: {missing}")
        if any(time.monotonic() - stamps[name] > 0.15 for name in measured_names):
            raise RuntimeError("ACT measured joint state is stale")
        odom = self.get_odom()
        if odom is None or time.time() - self._sensor_timestamps.get("odom", 0) > 0.15:
            raise RuntimeError("ACT requires current odometry")
        positions.update(linear_x=float(odom["linear_velocity"][0]),
                         linear_y=float(odom["linear_velocity"][1]),
                         angular_z=float(odom["angular_velocity"][2]))
        state = np.asarray([positions[name] for name in names], dtype=np.float32)
        # RobotClient stores the original ROS image orientation. Apply only
        # the recorded wrist rotation, then let the producer resize RGB.
        rotation = policy.io["raw_inputs"]["wrist_rgb"]["record_rotation_deg"]
        if rotation != 270:
            raise ValueError("Unsupported ACT wrist orientation")
        wrist_rgb = np.ascontiguousarray(np.rot90(wrist_rgb, k=1))
        expected = tuple(policy.io["raw_inputs"]["wrist_rgb"]["shape"])
        if wrist_rgb.shape != expected:
            raise RuntimeError(
                f"ACT wrist camera profile mismatch: rotated image {wrist_rgb.shape}, "
                f"expected {expected}; configure the right RGB stream to 640x480"
            )
        return head_rgb, wrist_rgb, state, mask, identity, stamp, now
