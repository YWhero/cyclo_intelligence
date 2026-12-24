"""Stamped RGB, named joints and raw pressure observations for the SH5 checkpoint."""
from collections import deque
import json
import logging
import time

import cv2
import numpy as np
from robot_client import RobotClient

IMAGE = "observation.images.rgb.cam_left_head"
JOINTS = [f"arm_r_joint{i}" for i in range(1, 8)] + [f"finger_r_joint{i}" for i in range(1, 21)]
TAXELS = [f"finger_r_sensor{i}/Present Pressure {j}" for i in range(1, 6) for j in range(1, 10)]
GROUPS = ["arm_right", "hand_right"]
logger = logging.getLogger(__name__)


def load_contract(root):
    contract = json.loads((root / "contract.json").read_text())
    mapping = json.loads((root / "cyclo_io_mapping.json").read_text())
    config = json.loads((root / "config.json").read_text())
    expected = dict(task=905, side="right", joints=JOINTS, taxels=TAXELS, horizon=16,
                    fps=30, camera=IMAGE, pressure_key="observation.tactile.right",
                    action_representation="absolute leader joint positions, radians")
    if any(contract.get(k) != v for k, v in expected.items()) or not contract.get("instruction"):
        raise ValueError("Expected the right-hand Task905 FastWAM contract")
    if (mapping.get("sh5_fastwam_side") != "right" or mapping.get("action_names") != JOINTS
            or mapping.get("state_names") != JOINTS + TAXELS):
        raise ValueError("Invalid SH5 FastWAM input or action channel order")
    shapes = {k: v["shape"] for k, v in config["input_features"].items()}
    if (config["type"] != "fastwam" or shapes != {IMAGE: [3, 192, 320], "observation.state": [72]}
            or config["output_features"]["action"]["shape"] != [27]
            or (config["proprio_dim"], config["action_horizon"], config["action_dim"]) != (72, 16, 27)):
        raise ValueError("Invalid SH5 FastWAM model dimensions")
    return contract


class Sh5FastwamClient(RobotClient):
    def __init__(self, robot_type):
        self.samples = {k: deque(maxlen=16) for k in ("camera", "joints", "pressure")}
        super().__init__(robot_type, tactile_names=["right_hand_pressure"],
                         enable_command_publishers=False, enable_preview_publisher=False)

    def _init_subscriptions(self):
        if self._action_groups[GROUPS[0]]["joint_names"] != JOINTS[:7] or (
                self._action_groups[GROUPS[1]]["joint_names"] != JOINTS[7:]):
            raise ValueError("Robot action groups differ from the checkpoint order")
        for group, key in (("cameras", "cam_left_head"), ("sensors", "right_hand_pressure"),
                           ("joint_groups", "follower_upper_body")):
            self._config[group] = {key: self._config[group][key]}
        super()._init_subscriptions()

    def _record(self, stream, msg, decode):
        try:
            stamp = msg.header.stamp
            ns = int(stamp.sec) * 10**9 + int(stamp.nanosec)
            if ns <= 0:
                raise ValueError("Missing header timestamp")
            value = decode(msg)
            with self._lock:
                self.samples[stream].append((ns, time.monotonic(), value))
        except Exception as exc:
            with self._lock:
                self.samples[stream].clear()
            logger.warning("Invalid SH5 %s observation: %s", stream, exc)

    def _update_joint(self, group, msg):
        def positions(m):
            if len(m.name) != len(m.position) or len(set(m.name)) != len(m.name):
                raise ValueError("Invalid JointState names or positions")
            by_name = dict(zip(m.name, m.position))
            out = np.array([by_name[name] for name in JOINTS], dtype=np.float32)
            if not np.isfinite(out).all():
                raise ValueError("Nonfinite joint position")
            return out
        self._record("joints", msg, positions)

    def _update_sensor(self, sensor, msg):
        def pressures(m):
            out = self._parse_hand_pressures(m, "r")
            if np.any((out < 0) | (out > 255)):
                raise ValueError("SH5 pressure outside raw uint8 range")
            return out
        self._record("pressure", msg, pressures)

    def _update_image(self, camera, msg):
        def rgb(m):
            bgr = cv2.imdecode(np.frombuffer(bytes(m.data), np.uint8), cv2.IMREAD_COLOR)
            if bgr is None:
                raise ValueError("Invalid head camera JPEG")
            return cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
        self._record("camera", msg, rgb)

    def observation(self):
        # Anchor on the newest joint measurement with causal camera and pressure samples.
        now = time.monotonic()
        with self._lock:
            history = {k: sorted((s for s in q if now - s[1] <= 0.15),
                                 key=lambda s: s[0], reverse=True) for k, q in self.samples.items()}
        for stamp, _, joints in history["joints"]:
            def latest(stream):
                return next((value for t, _, value in history[stream]
                             if 0 <= stamp - t <= int(self._sync_threshold_ms * 1e6)), None)
            rgb, pressure = latest("camera"), latest("pressure")
            if rgb is not None and pressure is not None:
                import catd_stream
                corrected = catd_stream.read([stamp / 1e9], clock='wall')
                if corrected is not None:
                    pressure = corrected[0][0]
                return rgb, np.concatenate((joints, pressure))
        raise RuntimeError("Waiting for fresh, timestamp-aligned head RGB, /joint_states and right_hand/finger_pressures")
