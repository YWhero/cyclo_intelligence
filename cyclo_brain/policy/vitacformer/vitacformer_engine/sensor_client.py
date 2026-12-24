# Copyright 2026 ROBOTIS CO., LTD.
# Licensed under the Apache License, Version 2.0.

"""Read-only SH5 subscriptions and causal histories for ViTacFormer.

This adapter extends the upstream RobotClient subscription hooks only inside
the ViTacFormer engine process. The common command publisher is unchanged.
"""

from collections import deque
import logging
import time

import numpy as np

from robot_client import RobotClient
from robot_client.robot_client import robot_schema

from .constants import CAMERA_NAME, JOINT_NAMES, TACTILE_BASELINE_SAMPLES

logger = logging.getLogger("vitacformer_engine")


def resample_history(samples, history_size, sample_hz, label, now=None):
    """Select the latest received frame at or before each target timestamp."""
    if isinstance(history_size, bool) or not isinstance(history_size, int) or history_size < 1:
        raise ValueError("history_size must be a positive integer")
    if isinstance(sample_hz, bool) or not np.isfinite(sample_hz) or sample_hz <= 0:
        raise ValueError("sample_hz must be finite and positive")
    if not samples:
        raise RuntimeError(f"{label} history is not ready")
    times = np.asarray([stamp for stamp, _ in samples], dtype=np.float64)
    if not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
        raise RuntimeError(f"{label} history timestamps must be finite and monotonic")
    now = time.monotonic() if now is None else now
    period = 1.0 / sample_hz
    tolerance = period + max(1e-9, period * 1e-6)
    age = now - times[-1]
    if not np.isfinite(age) or age < 0 or age > tolerance:
        raise RuntimeError(f"{label} history is stale or has an invalid clock")
    targets = times[-1] - np.arange(history_size - 1, -1, -1) * period
    indices = np.searchsorted(times, targets, side="right") - 1
    if np.any(indices < 0):
        raise RuntimeError(f"{label} history warmup incomplete")
    if np.any(targets - times[indices] > tolerance):
        raise RuntimeError(f"{label} history has a stale resampling gap")
    frames = np.stack([samples[index][1] for index in indices]).astype(np.float32)
    if not np.isfinite(frames).all():
        raise RuntimeError(f"{label} history contains NaN or Inf")
    return frames


class ViTacFormerSensorClient(RobotClient):
    def __init__(self, robot_type):
        # RobotClient marks itself open after allocating its resource lists.
        # A schema failure before that point must also be safe to finalize.
        self._closed = True
        self._stamped = {}
        self._stamped_errors = {}
        self._joint_history_samples = {}
        self._tactile_history_samples = {}
        self._tactile_calibration_samples = {}
        self._input_errors = {}
        try:
            super().__init__(robot_type)
        except Exception:
            self.close()
            raise

    def _init_subscriptions(self):
        cameras = self._config["cameras"]
        if CAMERA_NAME not in cameras:
            raise ValueError(f"ViTacFormer requires camera {CAMERA_NAME}")
        self._config["cameras"] = {CAMERA_NAME: cameras[CAMERA_NAME]}
        physical = {
            name: dict(cfg, joint_names=list(JOINT_NAMES))
            for name, cfg in self._config["joint_groups"].items()
            if not cfg.get("parent") and set(JOINT_NAMES).issubset(cfg["joint_names"])
        }
        if len(physical) != 1:
            raise ValueError("ViTacFormer requires one SH5 joint-state topic")
        self._config["joint_groups"] = physical
        section = robot_schema.load_robot_section(self._robot_type)
        sensors = robot_schema.get_tactile_topics(section)
        for name, cfg in sensors.items():
            if cfg["msg_type"] != "robotis_interfaces/msg/HandPressures":
                raise ValueError(f"Unsupported ViTacFormer tactile type: {cfg['msg_type']}")
            self._config["sensors"][name] = dict(cfg, kind="tactile")
        self._config["tactile_modalities"] = list(sensors)
        super()._init_subscriptions()

    def _update_joint(self, group_name, msg):
        # Store frames in YAML order even if /joint_states publishes a
        # differently ordered superset of the configured SH5 joints.
        super()._update_joint(group_name, msg)
        try:
            names = list(msg.name)
            positions = np.asarray(msg.position, dtype=np.float32)
            if len(names) != len(set(names)) or len(names) != len(positions):
                raise ValueError("joint names and positions must be unique and equally sized")
            wanted = self._config["joint_groups"][group_name]["joint_names"]
            lookup = dict(zip(names, positions))
            frame = np.asarray([lookup[name] for name in wanted], dtype=np.float32)
            if not np.isfinite(frame).all():
                raise ValueError("joint positions contain NaN or Inf")
            self._append_stamped("state", msg, frame)
            with self._lock:
                self._joint_history_samples.setdefault(group_name, deque(maxlen=512)).append(
                    (time.monotonic(), frame)
                )
                self._input_errors.pop(group_name, None)
        except (AttributeError, KeyError, TypeError, ValueError) as exc:
            with self._lock:
                self._input_errors[group_name] = str(exc)
            logger.debug("Invalid joint frame from %s: %s", group_name, exc)

    @staticmethod
    def _hand_pressure_taxels(msg):
        sensors = list(msg.sensors)
        if len(sensors) != 5:
            raise ValueError("HandPressures must contain five finger sensors")
        frames = []
        for sensor in sensors:
            raw = sensor.pressure_values
            frame = (np.frombuffer(raw, dtype=np.uint8) if isinstance(
                raw, (bytes, bytearray, memoryview)
            ) else np.asarray(raw)).astype(np.float32)
            if frame.size != 9 or not np.isfinite(frame).all():
                raise ValueError("Each finger must contain nine finite pressure values")
            frames.append(frame.reshape(3, 3))
        return np.stack(frames)

    def _update_sensor(self, sensor_name, msg):
        if self._config["sensors"][sensor_name].get("kind") != "tactile":
            return super()._update_sensor(sensor_name, msg)
        try:
            frame = self._hand_pressure_taxels(msg)
            try:
                ordered = self._ordered_pressure(msg, sensor_name)
                self._append_stamped(sensor_name, msg, ordered)
            except (AttributeError, ValueError) as exc:
                with self._lock:
                    self._stamped_errors[sensor_name] = str(exc)
            with self._lock:
                self._tactile_history_samples.setdefault(sensor_name, deque(maxlen=512)).append(
                    (time.monotonic(), frame)
                )
                calibration = self._tactile_calibration_samples.setdefault(sensor_name, [])
                import catd_stream
                if len(calibration) < TACTILE_BASELINE_SAMPLES:
                    if sensor_name == 'right_hand_pressure' and catd_stream.ENABLED.is_file():
                        calibration.clear()
                    else:
                        calibration.append(frame.copy())
                self._sensors[sensor_name] = {"taxels": frame}
                self._sensor_timestamps[sensor_name] = time.time()
                self._input_errors.pop(sensor_name, None)
        except (AttributeError, TypeError, ValueError) as exc:
            with self._lock:
                self._input_errors[sensor_name] = str(exc)
            logger.debug("Invalid tactile frame from %s: %s", sensor_name, exc)

    def _history_samples(self, store, name):
        with self._lock:
            if name in self._input_errors:
                raise RuntimeError(f"Invalid {name} frame: {self._input_errors[name]}")
            return list(store.get(name, ()))

    def get_joint_position_history(self, joint_names, history_size, sample_hz):
        names = list(joint_names)
        matches = [
            (name, cfg["joint_names"])
            for name, cfg in self._config["joint_groups"].items()
            if not cfg.get("parent") and set(names).issubset(cfg["joint_names"])
        ]
        if not names or len(matches) != 1:
            raise RuntimeError("ViTacFormer requires one physical joint group covering its state")
        group_name, configured_names = matches[0]
        frames = resample_history(
            self._history_samples(self._joint_history_samples, group_name),
            history_size, sample_hz, group_name,
        )
        return frames[:, [configured_names.index(name) for name in names]]

    def get_tactile_taxel_history(self, sensor_name, history_size, sample_hz):
        return resample_history(
            self._history_samples(self._tactile_history_samples, sensor_name),
            history_size, sample_hz, sensor_name,
        )

    def _wait_for(self, read, timeout):
        if isinstance(timeout, bool) or not np.isfinite(timeout) or timeout <= 0:
            raise ValueError("timeout must be finite and positive")
        deadline = time.monotonic() + timeout
        while True:
            try:
                return read()
            except RuntimeError as exc:
                if self._closed or time.monotonic() >= deadline:
                    raise RuntimeError(f"ViTacFormer input warmup timed out: {exc}") from exc
            time.sleep(0.01)

    def wait_for_joint_position_history(self, joint_names, history_size, sample_hz, timeout):
        return self._wait_for(
            lambda: self.get_joint_position_history(joint_names, history_size, sample_hz), timeout
        )

    def wait_for_tactile_taxel_history(self, sensor_name, history_size, sample_hz, timeout):
        return self._wait_for(
            lambda: self.get_tactile_taxel_history(sensor_name, history_size, sample_hz), timeout
        )

    def wait_for_tactile_samples(self, sensor_name, sample_count, timeout):
        if sample_count != TACTILE_BASELINE_SAMPLES:
            raise ValueError("ViTacFormer calibration requires exactly 20 frames")

        def read():
            with self._lock:
                samples = list(self._tactile_calibration_samples.get(sensor_name, ()))
            if len(samples) < sample_count:
                raise RuntimeError(f"Waiting for {sensor_name} baseline frames")
            return np.stack(samples)

        return self._wait_for(read, timeout)

    def action_dimension(self, action_keys):
        return sum(len(self._action_groups[key]["joint_names"]) for key in action_keys)


    @staticmethod
    def _ordered_pressure(msg, sensor_name):
        side = 'l' if sensor_name == 'left_hand_pressure' else 'r'
        names = [f'finger_{side}_sensor{i}' for i in range(1, 6)]
        sensors = {s.sensor_name: s for s in msg.sensors}
        if len(sensors) != 5 or set(sensors) != set(names):
            raise ValueError('Unexpected tactile sensor names')
        frames = []
        for name in names:
            sensor = sensors[name]
            channels = dict(zip(sensor.pressure_names, sensor.pressure_values))
            expected = [f'Present Pressure {i}' for i in range(1, 10)]
            if len(channels) != 9 or set(channels) != set(expected):
                raise ValueError('Unexpected tactile pressure names')
            frames.append([channels[k] for k in expected])
        return np.asarray(frames, dtype=np.float32).reshape(45)

    def _append_stamped(self, name, msg, frame):
        try:
            stamp = msg.header.stamp
            timestamp = float(stamp.sec) + float(stamp.nanosec) * 1e-9
            if timestamp <= 0 or timestamp > time.time() + .05:
                raise ValueError('Invalid sensor header timestamp')
            with self._lock:
                samples = self._stamped.setdefault(name, deque(maxlen=256 if name != CAMERA_NAME else 20))
                if samples and timestamp <= samples[-1][0]:
                    raise ValueError('Sensor timestamps must increase')
                samples.append((timestamp, frame.copy()))
                self._stamped_errors.pop(name, None)
        except (AttributeError, ValueError) as exc:
            with self._lock:
                self._stamped_errors[name] = str(exc)

    def _update_image(self, cam_name, msg):
        super()._update_image(cam_name, msg)
        import cv2
        # Decode this message rather than borrowing a potentially newer cached frame.
        data = bytes(msg.data) if isinstance(msg.data, (list, tuple)) else msg.data
        bgr = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        if bgr is not None:
            self._append_stamped(cam_name, msg, cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB))

    def get_aligned_raw_observation(self):
        names = ('state', 'left_hand_pressure', 'right_hand_pressure', CAMERA_NAME)
        with self._lock:
            for name in names:
                if name in self._stamped_errors:
                    raise RuntimeError(f'Invalid timestamp/input {name}: {self._stamped_errors[name]}')
            histories = {name: list(self._stamped.get(name, ())) for name in names}
        return align_raw_observation(histories, time.time())


def align_raw_observation(histories, now):
    names = ('state', 'left_hand_pressure', 'right_hand_pressure', CAMERA_NAME)
    if any(not histories.get(name) for name in names):
        raise RuntimeError('Timestamped sensor history is not ready')
    # A common 30 Hz grid; never use a message newer than its target.
    t = np.floor(min(now, *(histories[n][-1][0] for n in names[:3])) * 30) / 30
    result = {}
    for name in names:
        samples = histories[name]
        times = np.asarray([x[0] for x in samples])
        if not np.isfinite(times).all() or np.any(np.diff(times) <= 0):
            raise RuntimeError(f'{name}: nonmonotonic timestamp')
        max_age = .2 if name == CAMERA_NAME else .1
        if now - times[-1] > max_age or times[-1] > now + .05:
            raise RuntimeError(f'{name}: stale sensor timestamp')
        count, hz = (6, 10) if name == 'state' else (1, 30) if name == CAMERA_NAME else (18, 30)
        targets = t - np.arange(count - 1, -1, -1) / hz
        if name == 'right_hand_pressure':
            import catd_stream
            corrected = catd_stream.read(targets.tolist(), clock='wall')
            if corrected is not None:
                result[name] = corrected[0]
                continue
        indices = np.searchsorted(times, targets, side='right') - 1
        if np.any(indices < 0):
            raise RuntimeError(f'{name}: history warmup incomplete')
        tolerance = .2 if name == CAMERA_NAME else 1 / hz + 1e-6
        if np.any(targets - times[indices] > tolerance):
            raise RuntimeError(f'{name}: stale resampling gap')
        result[name] = np.stack([samples[i][1] for i in indices])
    image = result[CAMERA_NAME][0]
    if image.shape != (720, 1280, 3) or image.dtype != np.uint8:
        raise RuntimeError(f'Task905/943 needs uint8 RGB 1280x720; got {image.shape}. Bring up task_name:=Task_000905')
    state = result['state'].astype(np.float32)
    raw = np.concatenate([result['left_hand_pressure'], result['right_hand_pressure']], axis=1).astype(np.float32)
    if state.shape != (6, 54) or raw.shape != (18, 90) or not np.isfinite(state).all() or not np.isfinite(raw).all():
        raise RuntimeError('Invalid aligned state/tactile arrays')
    return state, raw, image, t
