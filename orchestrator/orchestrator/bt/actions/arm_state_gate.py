#!/usr/bin/env python3
#
# Copyright 2026 ROBOTIS CO., LTD.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.
#
# Author: Seongwoo Kim

"""Observe arm state or GR00T time-to-goal predictions for BT completion."""

import json
import math
import time
from typing import TYPE_CHECKING

from orchestrator.bt.actions.base_action import BaseAction
from orchestrator.bt.execution.tree_pause import TimerPause
from orchestrator.bt.bt_core import NodeStatus
from orchestrator.bt.constants import QOS_QUEUE_DEPTH
from rclpy.qos import QoSProfile
from rclpy.qos import ReliabilityPolicy
from sensor_msgs.msg import JointState

if TYPE_CHECKING:
    from rclpy.node import Node

DISTANCE_MODES = ('hand_mount_distance', 'thumb_motor_distance')


def gate_tf_buffer(node):
    """One nonblocking, observation-only TF listener per Task Engine."""
    from rclpy.duration import Duration
    from tf2_ros import Buffer, TransformListener

    shared = getattr(node, '_arm_state_gate_tf', None)
    if shared is None:
        buffer = Buffer(cache_time=Duration(seconds=5), node=node)
        shared = (buffer, TransformListener(buffer, node, spin_thread=False))
        node._arm_state_gate_tf = shared
    return shared[0]


def release_gate_tf(node):
    shared = getattr(node, '_arm_state_gate_tf', None)
    if shared is not None:
        shared[1].unregister()
        shared[0].clear()
        delattr(node, '_arm_state_gate_tf')


def capture_gate_distances(node):
    """Bounded, read-only TF capture; no listener survives the service request."""
    import rclpy
    reader = rclpy.create_node('cyclo_gate_capture', context=node.context,
                              use_global_arguments=False)
    reader.robot_type = node.robot_type
    try:
        gate_tf_buffer(reader)
        deadline = time.monotonic() + 1.5
        result = gate_distance_snapshot(reader)
        while any('error' in item for item in result['readings'].values()) and time.monotonic() < deadline:
            rclpy.spin_once(reader, timeout_sec=.05)
            result = gate_distance_snapshot(reader)
        return result
    finally:
        release_gate_tf(reader)
        reader.destroy_node()


def gate_transform(node, target, source, max_age_s, started_ros_s=None):
    from rclpy.time import Time

    transform = gate_tf_buffer(node).lookup_transform(target, source, Time())
    stamp = transform.header.stamp
    stamp_s = stamp.sec + stamp.nanosec * 1e-9
    age = node.get_clock().now().nanoseconds * 1e-9 - stamp_s
    if stamp_s and (not -0.2 <= age <= max_age_s
                    or (started_ros_s is not None and stamp_s < started_ros_s)):
        raise ValueError(f'stale TF: {target} <- {source}')
    return transform, stamp_s


def measure_gate_distance(node, left_frame, right_frame, max_age_s=1.0, started_ros_s=None):
    """3D distance between frame origins; a single TF uses common chain time."""
    if not left_frame or not right_frame or left_frame == right_frame:
        raise ValueError('Distance frames must be nonempty and different')
    transform, stamp = gate_transform(node, left_frame, right_frame, max_age_s, started_ros_s)
    xyz = transform.transform.translation
    distance = math.hypot(xyz.x, xyz.y, xyz.z)
    if not math.isfinite(distance):
        raise ValueError('Non-finite hand distance')
    return distance, stamp


def gate_distance_snapshot(node):
    """Read-only capture for the editor, using the robot's default frames."""
    sh5 = 'sh5' in str(getattr(node, 'robot_type', '')).lower()
    pairs = {
        'hand_mount_distance': ('hx5_d20_left_base', 'hx5_d20_right_base') if sh5
            else ('end_effector_l_link', 'end_effector_r_link'),
        'thumb_motor_distance': ('finger_l_link4', 'finger_r_link4'),
    }
    readings = {}
    for mode, (left, right) in pairs.items():
        reading = {'left_frame': left, 'right_frame': right}
        try:
            distance, stamp = measure_gate_distance(node, left, right)
            reading.update(distance_m=distance, stamp_s=stamp)
        except Exception as exc:
            reading['error'] = str(exc)
        readings[mode] = reading
    return {'robot_type': getattr(node, 'robot_type', ''), 'readings': readings}


def _coerce_names(value) -> list[str]:
    """Normalize XML/UI joint-name values into a list of non-empty strings."""
    if value is None:
        return []
    if isinstance(value, str):
        return [part.strip() for part in value.split(',') if part.strip()]
    if isinstance(value, (list, tuple)):
        return [str(part).strip() for part in value if str(part).strip()]
    text = str(value).strip()
    return [text] if text else []


def _coerce_positions(value) -> list[float]:
    """Normalize XML/UI position values into floats."""
    if value is None:
        return []
    if isinstance(value, str):
        return [
            float(part.strip())
            for part in value.split(',')
            if part.strip()
        ]
    if isinstance(value, (list, tuple)):
        return [float(part) for part in value]
    return [float(value)]


def _coerce_bool(value) -> bool:
    if isinstance(value, bool):
        return value
    if isinstance(value, str):
        return value.strip().lower() in ('true', '1', 'yes', 'on')
    return bool(value)


def _make_targets(side: str, joints, positions) -> list[tuple[str, float]]:
    joint_names = _coerce_names(joints)
    target_positions = _coerce_positions(positions)
    if len(joint_names) != len(target_positions):
        raise ValueError(
            'ArmStateGate: '
            f'{side}_target_joints and {side}_target_positions must have '
            f'the same length ({len(joint_names)} != '
            f'{len(target_positions)})'
        )
    return list(zip(joint_names, target_positions))


class ArmStateGate(TimerPause, BaseAction):
    """Gate a behavior tree until selected arm state conditions are met.

    Optional gripper detection gates SUCCESS behind a closed-then-opened
    sequence per selected gripper. This node observes joint states and optional
    hand-frame TF or GR00T time-to-goal predictions. It never commands motion.
    """

    pause_timer_fields = ('_start_time',)
    # Older missions must keep comparing frames until a seconds limit is saved.
    legacy_ports = {'ttg_threshold_frames'}

    def __init__(
        self,
        node: 'Node',
        left_target_joints: str = '',
        left_target_positions: str = '',
        right_target_joints: str = '',
        right_target_positions: str = '',
        joint_threshold: float = 0.01,
        detect_left_gripper: bool = False,
        detect_right_gripper: bool = False,
        left_gripper_joint: str = 'gripper_l_joint1',
        right_gripper_joint: str = 'gripper_r_joint1',
        gripper_closed_value: float = 1.0,
        gripper_open_value: float = 0.0,
        gripper_threshold: float = 0.05,
        timeout_sec: float = 0.0,
        condition_mode: str = 'joint_pose',
        arm_side: str = 'both',
        height_reference_frame: str = 'base_link',
        left_hand_frame: str = 'end_effector_l_link',
        right_hand_frame: str = 'end_effector_r_link',
        height_min_m: float = 0.0,
        require_work_visit: bool = True,
        work_height_max_m: float = 0.0,
        left_hand_joints: str = '',
        left_hand_min_positions: str = '',
        left_hand_max_positions: str = '',
        right_hand_joints: str = '',
        right_hand_min_positions: str = '',
        right_hand_max_positions: str = '',
        hold_sec: float = 0.0,
        feedback_timeout_sec: float = 1.0,
        left_hand_target_positions: str = '',
        right_hand_target_positions: str = '',
        hand_threshold: float = 0.25,
        start_delay_sec: float = 0.0,
        distance_target_m: float = 0.3,
        distance_tolerance_m: float = 0.03,
        distance_rule: str = 'within_tolerance',
        left_thumb_frame: str = 'finger_l_link4',
        right_thumb_frame: str = 'finger_r_link4',
        ttg_threshold_frames: float | None = None,
        ttg_threshold_sec: float = 1.0,
    ):
        super().__init__(node, name='ArmStateGate')
        self.condition_mode = str(condition_mode).strip().lower()
        self.arm_side = str(arm_side).strip().lower()
        if self.condition_mode not in ('joint_pose', 'height_and_hand', 'height_only', 'ttg', *DISTANCE_MODES):
            raise ValueError('ArmStateGate: unknown condition_mode')
        self.ttg_mode = self.condition_mode == 'ttg'
        self.distance_mode = self.condition_mode in DISTANCE_MODES
        self.height_mode = self.condition_mode in ('height_and_hand', 'height_only')
        if self.arm_side not in ('left', 'right', 'both'):
            raise ValueError('ArmStateGate: arm_side must be left, right or both')
        self.sides = ('left', 'right') if self.arm_side == 'both' else (self.arm_side,)
        self.left_targets = []
        self.right_targets = []
        if self.condition_mode == 'joint_pose':
            for side in self.sides:
                names, positions = {
                    'left': (left_target_joints, left_target_positions),
                    'right': (right_target_joints, right_target_positions),
                }[side]
                targets = _make_targets(side, names, positions)
                setattr(self, f'{side}_targets', targets)

        self.joint_threshold = float(joint_threshold)
        self.detect_left_gripper = 'left' in self.sides and _coerce_bool(detect_left_gripper)
        self.detect_right_gripper = 'right' in self.sides and _coerce_bool(detect_right_gripper)
        self.left_gripper_joint = str(left_gripper_joint)
        self.right_gripper_joint = str(right_gripper_joint)
        self.gripper_closed_value = float(gripper_closed_value)
        self.gripper_open_value = float(gripper_open_value)
        self.gripper_threshold = float(gripper_threshold)
        self.timeout_sec = float(timeout_sec)
        self.hold_sec = float(hold_sec)
        self.feedback_timeout_sec = float(feedback_timeout_sec)
        self.hand_threshold = float(hand_threshold)
        self.start_delay_sec = float(start_delay_sec)
        if not math.isfinite(self.hold_sec) or self.hold_sec < 0:
            raise ValueError('ArmStateGate: hold_sec must be finite and nonnegative')
        if not math.isfinite(self.hand_threshold) or self.hand_threshold < 0:
            raise ValueError('ArmStateGate: hand_threshold must be finite and nonnegative')
        if not math.isfinite(self.start_delay_sec) or self.start_delay_sec < 0:
            raise ValueError('ArmStateGate: start_delay_sec must be finite and nonnegative')
        if self.timeout_sec > 0 and self.start_delay_sec >= self.timeout_sec:
            raise ValueError('ArmStateGate: timeout_sec must exceed start_delay_sec')
        self.height_reference_frame = str(height_reference_frame).strip()
        self.hand_frames = {'left': str(left_hand_frame).strip(), 'right': str(right_hand_frame).strip()}
        self.thumb_frames = {'left': str(left_thumb_frame).strip(), 'right': str(right_thumb_frame).strip()}
        self.distance_target_m = float(distance_target_m)
        self.distance_tolerance_m = float(distance_tolerance_m)
        self.distance_rule = str(distance_rule).strip().lower()
        self._distance_hold_stamp = None
        # SH5 HX5 rev2 does not publish the SG2 end_effector_* frames. Keep
        # custom frames, but migrate the old default for existing saved trees.
        if 'sh5' in str(getattr(node, 'robot_type', '')).lower():
            for side, short in (('left', 'l'), ('right', 'r')):
                if self.hand_frames[side] in ('', f'end_effector_{short}_link'):
                    self.hand_frames[side] = f'hx5_d20_{side}_base'
        self.height_min_m = float(height_min_m)
        self.require_work_visit = self.condition_mode == 'height_and_hand' and _coerce_bool(require_work_visit)
        self.work_height_max_m = float(work_height_max_m)
        self.hand_ranges = {}
        self._ttg_sub = None
        self._ttg_sample = None
        self._ttg_after = None
        self._ttg_last_stamp = None
        if self.ttg_mode:
            self._ttg_key = 'seconds' if ttg_threshold_frames is None else 'frames'
            self._ttg_unit = 's' if self._ttg_key == 'seconds' else 'frames'
            limit = ttg_threshold_sec if ttg_threshold_frames is None else ttg_threshold_frames
            if isinstance(limit, bool) or not math.isfinite(float(limit)) or float(limit) < 0:
                raise ValueError('ArmStateGate: TTG threshold must be finite and nonnegative')
            self._ttg_limit = float(limit)
            if not math.isfinite(self.timeout_sec) or self.timeout_sec < 0:
                raise ValueError('ArmStateGate: timeout_sec must be finite and nonnegative')
            if not math.isfinite(self.feedback_timeout_sec) or self.feedback_timeout_sec <= 0:
                raise ValueError('ArmStateGate: feedback_timeout_sec must be positive and finite')
        if self.distance_mode:
            for label, value in [('distance_target_m', self.distance_target_m),
                                 ('distance_tolerance_m', self.distance_tolerance_m),
                                 ('timeout_sec', self.timeout_sec)]:
                if not math.isfinite(value) or value < 0:
                    raise ValueError(f'ArmStateGate: {label} must be finite and nonnegative')
            if self.distance_rule not in ('within_tolerance', 'at_most', 'at_least'):
                raise ValueError('ArmStateGate: unknown distance_rule')
            frames = self.hand_frames if self.condition_mode == 'hand_mount_distance' else self.thumb_frames
            if not all(frames.values()) or frames['left'] == frames['right']:
                raise ValueError('ArmStateGate: distance frames must be nonempty and different')
            if not math.isfinite(self.feedback_timeout_sec) or self.feedback_timeout_sec <= 0:
                raise ValueError('ArmStateGate: feedback_timeout_sec must be positive and finite')
        if self.height_mode:
            if not math.isfinite(self.timeout_sec) or self.timeout_sec < 0:
                raise ValueError('ArmStateGate: timeout_sec must be finite and nonnegative')
            if not self.height_reference_frame or any(not self.hand_frames[s] for s in self.sides):
                raise ValueError('ArmStateGate: height reference and selected hand frames are required')
            if any(self.hand_frames[s] == self.height_reference_frame for s in self.sides):
                raise ValueError('ArmStateGate: hand frame must differ from height reference frame')
            if not math.isfinite(self.height_min_m) or not math.isfinite(self.work_height_max_m):
                raise ValueError('ArmStateGate: heights must be finite')
            if self.require_work_visit and self.work_height_max_m >= self.height_min_m:
                raise ValueError('ArmStateGate: work_height_max_m must be below height_min_m')
            if not math.isfinite(self.feedback_timeout_sec) or self.feedback_timeout_sec <= 0:
                raise ValueError('ArmStateGate: feedback_timeout_sec must be positive and finite')
        self._needs_joints = self.condition_mode in ('joint_pose', 'height_and_hand')
        for side in (self.sides if self._needs_joints else ()):
            names, target, lows, highs = {
                'left': (left_hand_joints, left_hand_target_positions, left_hand_min_positions, left_hand_max_positions),
                'right': (right_hand_joints, right_hand_target_positions, right_hand_min_positions, right_hand_max_positions),
            }[side]
            if self.condition_mode != 'height_and_hand' and not _coerce_positions(target):
                continue
            names = _coerce_names(names)
            if _coerce_positions(target):
                targets = _coerce_positions(target)
                lows = [value - self.hand_threshold for value in targets]
                highs = [value + self.hand_threshold for value in targets]
            else:
                lows, highs = _coerce_positions(lows), _coerce_positions(highs)
            if not names or len(names) != len(lows) or len(names) != len(highs):
                raise ValueError(f'ArmStateGate: {side} hand joints and targets/ranges must have matching nonzero lengths')
            if len(set(names)) != len(names) or any(
                not math.isfinite(lo) or not math.isfinite(hi) or lo > hi
                for lo, hi in zip(lows, highs)
            ):
                raise ValueError(f'ArmStateGate: invalid {side} hand ranges')
            self.hand_ranges[side] = list(zip(names, lows, highs))
        if self.hand_ranges and (not math.isfinite(self.feedback_timeout_sec) or self.feedback_timeout_sec <= 0):
            raise ValueError('ArmStateGate: feedback_timeout_sec must be positive and finite')
        if self.condition_mode == 'joint_pose':
            for side in self.sides:
                if not getattr(self, f'{side}_targets') and side not in self.hand_ranges:
                    raise ValueError(f'ArmStateGate: provide at least one {side} arm or hand target joint.')

        qos_profile = QoSProfile(
            depth=QOS_QUEUE_DEPTH,
            reliability=(ReliabilityPolicy.BEST_EFFORT if self.condition_mode == 'height_and_hand' or self.hand_ranges
                         else ReliabilityPolicy.RELIABLE),
        )
        self.joint_state = None
        self._start_time = None
        self._start_ros_s = None
        self._left_gripper_closed = False
        self._left_gripper_opened = False
        self._right_gripper_closed = False
        self._right_gripper_opened = False
        self._missing_joints_warned = set()
        self._joint_samples = {}
        self._work_seen = set()
        self._condition_since = None
        self._last_condition = ''
        self._last_progress_log = 0.0
        self._height_tf = None
        self._height_stamps = {}
        self._height_hold_stamps = {}
        self.joint_state_sub = None
        self._feedback_qos = qos_profile
        self._terminal = None

    def _close_feedback(self):
        if self.joint_state_sub is not None:
            self.node.destroy_subscription(self.joint_state_sub)
            self.joint_state_sub = None
        if self._ttg_sub is not None:
            self.node.destroy_subscription(self._ttg_sub)
            self._ttg_sub = None
        if not self.ttg_mode:
            release_gate_tf(self.node)

    def _clear_ttg(self):
        self._ttg_sample = None
        self._condition_since = None

    def _ttg_callback(self, msg):
        # TtgTelemetry timestamps the prediction in Unix seconds. Heartbeats
        # repeat that stamp and cannot extend a hold or refresh a stale sample.
        if self._ttg_after is None or getattr(self, '_paused_at', None) is not None:
            return
        try:
            data = json.loads(msg.data)
            # The publisher converts frames with the active policy rate. Never
            # treat a frame count as seconds when the rate is unavailable.
            value, stamp = data[self._ttg_key], data['timestamp']
            if (data['available'] is not True
                    or any(type(x) not in (int, float) or not math.isfinite(x) or x < 0
                           for x in (value, stamp))
                    or stamp < self._ttg_after
                    or not 0 <= time.time() - stamp <= self.feedback_timeout_sec):
                self._clear_ttg()
                return
        except (KeyError, TypeError, ValueError, OverflowError, RecursionError):
            self._clear_ttg()
            return

        # Keep the watermark even if unavailable feedback breaks the hold.
        if self._ttg_last_stamp is not None and stamp <= self._ttg_last_stamp:
            return
        self._ttg_last_stamp = stamp
        instruction = data.get('instruction', '')
        if not isinstance(instruction, str):
            self._clear_ttg()
            return
        source = (data.get('model_path'), instruction.strip())
        supervisor = getattr(self.node, 'inference_supervisor', None)
        if supervisor is not None and supervisor.backend is not None:
            if (supervisor.backend != 'groot' or not supervisor.running
                    or source != (supervisor.model_path, supervisor.instruction.strip())):
                self._clear_ttg()
                return

        if self._ttg_sample is not None:
            _, previous, previous_source = self._ttg_sample
            if source != previous_source or stamp - previous > self.feedback_timeout_sec:
                self._condition_since = None
        self._ttg_sample = (value, stamp, source)
        if value > self._ttg_limit:
            self._condition_since = None
        elif self._condition_since is None:
            self._condition_since = stamp

    def _tick_ttg(self):
        now = time.monotonic()
        if self._ttg_sample is not None:
            age = time.time() - self._ttg_sample[1]
            if not 0 <= age <= self.feedback_timeout_sec:
                self._clear_ttg()
        reason = 'Waiting for a fresh GR00T prediction on /groot/ttg'
        held = None
        if self._ttg_sample is not None:
            value, stamp, _ = self._ttg_sample
            reason = (f'TTG {value:.4f} {self._ttg_unit}, '
                      f'finish at ≤ {self._ttg_limit:g} {self._ttg_unit}')
            if self._condition_since is not None:
                held = stamp - self._condition_since
                reason += f', held {held:.2f}/{self.hold_sec:g} s'
        self._last_condition = reason
        if self._timed_out():
            self.log_error(f'Timeout: {reason}')
            return NodeStatus.FAILURE
        if self._delay_active(now):
            return NodeStatus.RUNNING
        if held is not None and held >= self.hold_sec:
            self.log_info(reason)
            return NodeStatus.SUCCESS
        if now - self._last_progress_log >= 2:
            self.log_info(reason)
            self._last_progress_log = now
        return NodeStatus.RUNNING

    def _joint_state_callback(self, msg):
        self.joint_state = msg
        now = time.monotonic()
        stamp = getattr(getattr(msg, 'header', None), 'stamp', None)
        stamp_s = (stamp.sec + stamp.nanosec * 1e-9) if stamp is not None else None
        for index, name in enumerate(msg.name):
            position = msg.position[index] if index < len(msg.position) else float('nan')
            if math.isfinite(position):
                self._joint_samples[name] = (position, now, stamp_s)
            else:
                self._joint_samples.pop(name, None)

    def _stamp_fresh(self, stamp_s):
        # Zero stamps are accepted for unstamped JointState/static TF; receipt
        # freshness is still required for every hand joint.
        if stamp_s is None or stamp_s == 0:
            return True
        age = self.node.get_clock().now().nanoseconds * 1e-9 - stamp_s
        return -0.2 <= age <= self.feedback_timeout_sec

    def _hand_in_range(self, side, now):
        for name, lo, hi in self.hand_ranges[side]:
            sample = self._joint_samples.get(name)
            if (sample is None or sample[1] < self._start_time
                    or now - sample[1] > self.feedback_timeout_sec
                    or not self._stamp_fresh(sample[2])):
                return False, f'Waiting for fresh {side} hand joint: {name}'
            if not lo <= sample[0] <= hi:
                return False, f'{side} hand outside range: {name}={sample[0]:.3f} not in [{lo:.3f}, {hi:.3f}]'
        return True, ''

    def _hand_height(self, side):
        # Shared observer only. Latest common TF time avoids camera-style
        # extrapolation; freshness prevents accepting a stopped TF publisher.
        transform, stamp = gate_transform(self.node, self.height_reference_frame,
            self.hand_frames[side], self.feedback_timeout_sec, self._start_ros_s)
        height = transform.transform.translation.z
        if not math.isfinite(height):
            raise ValueError(f'non-finite {side} hand height')
        self._height_stamps[side] = stamp
        return height

    def _tick_distance(self):
        now = time.monotonic()
        frames = self.hand_frames if self.condition_mode == 'hand_mount_distance' else self.thumb_frames
        stamp = None
        satisfied = False
        try:
            distance, stamp = measure_gate_distance(self.node, frames['left'], frames['right'],
                self.feedback_timeout_sec, self._start_ros_s)
            target = self.distance_target_m
            satisfied = {'within_tolerance': abs(distance - target) <= self.distance_tolerance_m,
                         'at_most': distance <= target, 'at_least': distance >= target}[self.distance_rule]
            reason = (f'{self.condition_mode}: {distance:.4f} m; {self.distance_rule} '
                      f'target={target:.4f} m tolerance={self.distance_tolerance_m:.4f} m '
                      f'({frames["left"]} <-> {frames["right"]})')
        except Exception as exc:
            reason = f'Waiting for {self.condition_mode} TF: {exc}'
        self._last_condition = reason
        if self._timed_out():
            self.log_error(f'Timeout: {reason}; hold={self.hold_sec:.2f} s')
            return NodeStatus.FAILURE
        if self._delay_active(now):
            return NodeStatus.RUNNING
        if self._condition_since is None:
            self._distance_hold_stamp = stamp
        held = self._hold_reached(satisfied, now)
        if held and (self.hold_sec == 0 or stamp == 0 or stamp > self._distance_hold_stamp):
            self.log_info(reason + f'; held for {self.hold_sec:.2f} s')
            return NodeStatus.SUCCESS
        if now - self._last_progress_log >= 2:
            self.log_info(reason)
            self._last_progress_log = now
        return NodeStatus.RUNNING

    def _height_and_hand_condition(self, now):
        heights = {}
        for side in self.sides:
            try:
                heights[side] = self._hand_height(side)
            except Exception as exc:
                return False, f'Waiting for {side} hand height: {exc}'
        for side, height in heights.items():
            if self.require_work_visit and side not in self._work_seen and height <= self.work_height_max_m:
                self._work_seen.add(side)
                self.log_info(f'{side} work visit observed: height={height:.3f} m')
        if self.require_work_visit and any(s not in self._work_seen for s in self.sides):
            return False, f'Waiting for work visit below {self.work_height_max_m:.3f} m; heights={heights}'
        for side, height in heights.items():
            if height < self.height_min_m:
                return False, f'{side} height {height:.3f} m below finish {self.height_min_m:.3f} m'
            if self.condition_mode == 'height_and_hand':
                closed, reason = self._hand_in_range(side, now)
                if not closed:
                    return False, reason
        label = 'Height reached' if self.condition_mode == 'height_only' else 'Height and hand ranges reached'
        return True, f'{label}: {heights}'

    def _hold_reached(self, satisfied, now):
        if not satisfied:
            self._condition_since = None
            return False
        if self._condition_since is None:
            self._condition_since = now
        return now - self._condition_since >= self.hold_sec and not (
            self.hold_sec > 0 and any(self._joint_samples[name][1] <= self._condition_since
                                     for ranges in self.hand_ranges.values() for name, _, _ in ranges)
        )

    def _delay_active(self, now):
        remaining = self.start_delay_sec - (now - self._start_time)
        if remaining <= 0:
            return False
        self._condition_since = None
        if now - self._last_progress_log >= 2:
            self.log_info(f'Completion checking starts in {remaining:.2f} s')
            self._last_progress_log = now
        return True

    def _tick_height_and_hand(self):
        now = time.monotonic()
        satisfied, reason = self._height_and_hand_condition(now)
        self._last_condition = reason
        if self._timed_out():
            self.log_error(f'Timeout: {reason}; hold={self.hold_sec:.2f} s')
            return NodeStatus.FAILURE
        if self._delay_active(now):
            return NodeStatus.RUNNING
        if self.condition_mode == 'height_only' and self._condition_since is None:
            self._height_hold_stamps = dict(self._height_stamps)
        if self._hold_reached(satisfied, now):
            if self.condition_mode == 'height_only' and self.hold_sec > 0 and any(
                self._height_stamps.get(side) is None or (
                    self._height_stamps[side] != 0
                    and self._height_stamps[side] <= self._height_hold_stamps.get(side, 0))
                for side in self.sides
            ):
                return NodeStatus.RUNNING
            self.log_info(f'{reason}; held for {self.hold_sec:.2f} s')
            return NodeStatus.SUCCESS
        if now - self._last_progress_log >= 2.0:
            self.log_info(reason + (f'; holding {now - self._condition_since:.2f}/{self.hold_sec:.2f} s'
                                   if satisfied else ''))
            self._last_progress_log = now
        return NodeStatus.RUNNING

    def _is_close(self, value: float, target: float, threshold: float) -> bool:
        return abs(value - target) <= threshold

    def _warn_missing_once(self, joint_name: str):
        if joint_name in self._missing_joints_warned:
            return
        self._missing_joints_warned.add(joint_name)
        self.log_warn(f"Joint '{joint_name}' not found in /joint_states")

    def _joint_value(self, joint_name: str, name_to_idx: dict):
        idx = name_to_idx.get(joint_name)
        positions = getattr(self.joint_state, 'position', [])
        if idx is None or idx >= len(positions):
            self._warn_missing_once(joint_name)
            return None
        return positions[idx]

    def _update_gripper(
        self,
        enabled: bool,
        joint_name: str,
        closed_seen: bool,
        opened_seen: bool,
        name_to_idx: dict,
    ) -> tuple[bool, bool]:
        if not enabled:
            return True, True

        value = self._joint_value(joint_name, name_to_idx)
        if value is None:
            return closed_seen, opened_seen

        if not closed_seen and self._is_close(
            value, self.gripper_closed_value, self.gripper_threshold,
        ):
            closed_seen = True
            self.log_info(f"Gripper '{joint_name}' closed detected")

        if closed_seen and not opened_seen and self._is_close(
            value, self.gripper_open_value, self.gripper_threshold,
        ):
            opened_seen = True
            self.log_info(f"Gripper '{joint_name}' opened detected")

        return closed_seen, opened_seen

    def _targets_reached(self, name_to_idx: dict) -> bool:
        for joint_name, target in self.left_targets + self.right_targets:
            if self.hand_ranges:
                sample = self._joint_samples.get(joint_name)
                if (sample is None or sample[1] < self._start_time
                        or time.monotonic() - sample[1] > self.feedback_timeout_sec
                        or not self._stamp_fresh(sample[2])):
                    return False
                value = sample[0]
            else:
                value = self._joint_value(joint_name, name_to_idx)
            if value is None:
                return False
            if not self._is_close(value, target, self.joint_threshold):
                return False
        return True

    def _timed_out(self) -> bool:
        if self.timeout_sec <= 0.0 or self._start_time is None:
            return False
        return time.monotonic() - self._start_time >= self.timeout_sec

    def tick(self) -> NodeStatus:
        if self._terminal is not None:
            return self._terminal
        if self.joint_state_sub is None and self._needs_joints:
            self.joint_state_sub = self.node.create_subscription(
                JointState, '/joint_states', self._joint_state_callback, self._feedback_qos)
        result = self._tick()
        if result != NodeStatus.RUNNING:
            self._terminal = result
            self._close_feedback()
        return result

    def _tick(self) -> NodeStatus:
        if self._start_time is None:
            self._start_time = time.monotonic()
            if self.height_mode or self.distance_mode or self.hand_ranges:
                self._start_ros_s = self.node.get_clock().now().nanoseconds * 1e-9
            if self.ttg_mode:
                from std_msgs.msg import String
                self._ttg_after = time.time() + self.start_delay_sec
                self._ttg_sub = self.node.create_subscription(
                    String, '/groot/ttg', self._ttg_callback, self._feedback_qos)
                self.log_info(f'Waiting for GR00T TTG ≤ {self._ttg_limit:g} {self._ttg_unit}')
                return NodeStatus.RUNNING
            self._missing_joints_warned.clear()
            self.log_info(f'Waiting for {self.arm_side} {self.condition_mode} conditions')
            return NodeStatus.RUNNING

        if self.ttg_mode:
            return self._tick_ttg()
        if self.height_mode:
            return self._tick_height_and_hand()
        if self.distance_mode:
            return self._tick_distance()

        if self.joint_state is None:
            if self._timed_out():
                self.log_error('Timeout waiting for /joint_states')
                return NodeStatus.FAILURE
            return NodeStatus.RUNNING

        name_to_idx = {
            name: idx for idx, name in enumerate(self.joint_state.name)
        }

        self._left_gripper_closed, self._left_gripper_opened = (
            self._update_gripper(
                self.detect_left_gripper,
                self.left_gripper_joint,
                self._left_gripper_closed,
                self._left_gripper_opened,
                name_to_idx,
            )
        )
        self._right_gripper_closed, self._right_gripper_opened = (
            self._update_gripper(
                self.detect_right_gripper,
                self.right_gripper_joint,
                self._right_gripper_closed,
                self._right_gripper_opened,
                name_to_idx,
            )
        )

        grippers_done = (
            self._left_gripper_opened and self._right_gripper_opened
        )
        now = time.monotonic()
        if self._delay_active(now):
            return NodeStatus.RUNNING
        hands_done = all(self._hand_in_range(side, now)[0] for side in self.hand_ranges)
        if self._hold_reached(grippers_done and hands_done and self._targets_reached(name_to_idx), now):
            self.log_info('Arm joint targets reached')
            return NodeStatus.SUCCESS

        if self._timed_out():
            self.log_error('Timeout waiting for arm joint targets')
            return NodeStatus.FAILURE
        return NodeStatus.RUNNING

    def reset(self):
        self._close_feedback()
        self._terminal = None
        self._ttg_after = None
        self._ttg_last_stamp = None
        self._ttg_sample = None
        super().reset()
        self._start_time = None
        self._start_ros_s = None
        self._left_gripper_closed = False
        self._left_gripper_opened = False
        self._right_gripper_closed = False
        self._right_gripper_opened = False
        self._missing_joints_warned.clear()
        self.joint_state = None
        self._joint_samples.clear()
        self._work_seen.clear()
        self._condition_since = None
        self._last_condition = ''
        self._last_progress_log = 0.0
        self._distance_hold_stamp = None
        self._height_stamps.clear()
        self._height_hold_stamps.clear()

    def pause(self):
        super().pause()
        # A paused interval cannot count as continuously observed completion.
        self._condition_since = None

    def resume(self):
        was_paused = getattr(self, '_paused_at', None) is not None
        super().resume()
        if self.ttg_mode and was_paused and self._start_time is not None:
            self._clear_ttg()
            remaining = max(0.0, self._start_time + self.start_delay_sec - time.monotonic())
            self._ttg_after = time.time() + remaining
