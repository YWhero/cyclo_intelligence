#!/usr/bin/env python3
"""NAM USB pedals for task poses and backend recording controls."""
import fcntl
import json
import math
import threading

import yaml
import websocket
import os
from pathlib import Path
import struct
import time

import rclpy
from rclpy.node import Node
from rclpy.executors import ExternalShutdownException
from rclpy.qos import QoSProfile, DurabilityPolicy
from ament_index_python.packages import get_package_share_directory
from std_msgs.msg import String
from robotis_interfaces.msg import ControlModeStatus, ControlModeCommand
from std_srvs.srv import SetBool, Trigger
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from builtin_interfaces.msg import Duration


# Absolute (left metres, CCW degrees) targets in the initial odometry frame.
BASE_POSES = tuple((offset, degrees) for offset in (-.01, 0., .01, 0.)
                   for degrees in (0, -5, 5))
POSE_LABELS = [({-.01: '오', 0.: '중', .01: '왼'}[offset] +
                {0: '중', -5: '오', 5: '왼'}[degrees]) for offset, degrees in BASE_POSES]
# Allow the recorder's 150s service call plus status delivery.
RECORD_START_TIMEOUT_SEC = 180.0
CONTROL_SOURCE_TIMEOUT_SEC = 30.0
HEAD_YAWS = (.01, 0., .01)


class RecordingOffsets:
    def __init__(self, node):
        from geometry_msgs.msg import Twist
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import JointState
        from rclpy.qos import qos_profile_sensor_data
        self.twist = Twist
        self.node = node
        self.base = None
        self.head = None
        node.create_subscription(Odometry, '/odom', self.odometry, qos_profile_sensor_data)
        node.create_subscription(JointState, '/joint_states', self.joints, qos_profile_sensor_data)
        self.pose = self.angles = self.origin = None
        self.pose_at = self.head_at = 0.
        self.index = 0
        self.active = False
        self.settled = None

        self.arrived_index = None
        self.status_publisher = node.create_publisher(String, '/data/recording/base_offset', 1)
        node.create_timer(.5, self.publish_status)

    def publish_status(self):
        now = time.monotonic()
        current = self.arrived_index
        phase = 'ready'
        if self.active:
            phase, current = 'moving', None
        elif self.origin is not None:
            phase = 'unknown'
            if current is not None and now - self.pose_at <= .5:
                x, y, yaw = self.pose
                ox, oy, heading = self.origin
                offset, degrees = BASE_POSES[current]
                distance = math.hypot(ox - math.sin(heading)*offset - x,
                                      oy + math.cos(heading)*offset - y)
                error = math.remainder(heading + math.radians(degrees) - yaw, 2*math.pi)
                if distance <= .002 and abs(error) <= math.radians(.5):
                    phase = 'arrived'
            if phase == 'unknown':
                current = None
        self.status_publisher.publish(String(data=json.dumps({
            'steps': POSE_LABELS, 'current': current, 'phase': phase,
            'target': self.index % len(BASE_POSES),
        }, ensure_ascii=False)))

    def odometry(self, msg):
        p = msg.pose.pose
        q = p.orientation
        yaw = math.atan2(2*(q.w*q.z + q.x*q.y), 1-2*(q.y*q.y + q.z*q.z))
        self.pose = (p.position.x, p.position.y, yaw)
        self.pose_at = time.monotonic()

    def joints(self, msg):
        positions = dict(zip(msg.name, msg.position))
        if 'head_joint1' in positions and 'head_joint2' in positions:
            self.angles = (positions['head_joint1'], positions['head_joint2'])
            self.head_at = time.monotonic()

    def step(self, now):
        if (not self.pose or not self.angles or now-min(self.pose_at, self.head_at) > .5
                or not all(map(math.isfinite, (*self.pose, *self.angles)))):
            raise ValueError('Missing fresh odometry or head feedback')
        if self.origin is None:
            self.origin = self.pose
        x, y, yaw = self.pose
        ox, oy, heading = self.origin
        offset, degrees = BASE_POSES[self.index % len(BASE_POSES)]
        dx = ox - math.sin(heading)*offset - x
        dy = oy + math.cos(heading)*offset - y
        error = math.remainder(heading + math.radians(degrees) - yaw, 2*math.pi)
        distance = math.hypot(dx, dy)
        if distance > .04 or abs(error) > math.radians(18):
            # This attempt ends here. Only a new record-start gesture calls step again.
            self.origin = None
            self.arrived_index = None
            self.index = 0
            raise ValueError(
                f'Base outside recording offset range ({distance*100:.1f} cm, '
                f'{math.degrees(error):+.1f} deg). Press center again to start '
                'the sequence from the current base pose.')
        target = HEAD_YAWS[self.index % len(HEAD_YAWS)]
        if self.base is None:
            self.base = self.node.create_publisher(self.twist, '/cmd_vel', 1)
            self.head = self.node.create_publisher(
                JointTrajectory, '/leader/joystick_controller_left/joint_trajectory', 1)
        if not self.base.get_subscription_count() or not self.head.get_subscription_count():
            if self.active:
                raise ValueError('Recording offset controller disconnected')
            return False
        if not self.active:
            self.active = True
            self.settled = None
            self.head.publish(JointTrajectory(joint_names=['head_joint1', 'head_joint2'],
                points=[JointTrajectoryPoint(positions=[self.angles[0], target],
                                             time_from_start=Duration(sec=1))]))
        cmd = self.twist()
        if math.hypot(dx, dy) > .002:
            cmd.linear.x = max(-.02, min(.02, 2*(math.cos(yaw)*dx + math.sin(yaw)*dy)))
            cmd.linear.y = max(-.02, min(.02, 2*(-math.sin(yaw)*dx + math.cos(yaw)*dy)))
        if abs(error) > math.radians(.5):
            cmd.angular.z = max(-.12, min(.12, 2*error))
        self.base.publish(cmd)
        if cmd.linear.x or cmd.linear.y or cmd.angular.z or abs(target-self.angles[1]) > .004:
            self.settled = None
        elif self.settled is None:
            self.settled = now
        if self.settled is not None and now-self.settled >= .3:
            self.arrived_index = self.index % len(BASE_POSES)
            return True
        return False

    def stop(self):
        try:
            if self.active and rclpy.ok():
                self.base.publish(self.twist())
        finally:
            for publisher in (self.base, self.head):
                if publisher is not None:
                    self.node.destroy_publisher(publisher)
            self.base = self.head = None
            self.active = False


def record_hand_positions(side, hand, presets, preset_name='parallel'):
    parallel = presets['presets'][preset_name]
    pose = parallel.get('left_release', parallel['release']) if side == 'left' else parallel['release']
    positions = [float(value) for finger in ('thumb', 'index', 'middle', 'ring', 'little')
                 for value in pose[finger]]
    if side == 'left' and 'left_release' not in parallel:
        positions = [-value if i + 1 in presets['mirrored_joints'] else value
                     for i, value in enumerate(positions)]
    if len(positions) != len(hand['joint_names']) or not all(map(math.isfinite, positions)):
        raise ValueError(f'Invalid {preset_name} curl 0% hand pose')
    return positions


class CenterPress:
    def __init__(self):
        self.started = None
        self.cancelled = False

    def press(self, now):
        if self.started is None:
            self.started = now
            self.cancelled = False

    def tick(self, now):
        if self.started is not None and not self.cancelled and now - self.started >= 2.0:
            self.cancelled = True
            return 'left'

    def release(self, now):
        event = self.tick(now)
        if self.started is not None and not self.cancelled and now - self.started >= 0.2:
            event = 'right'
        self.started = None
        return event


class TaskPedals(Node):
    def __init__(self):
        super().__init__('usb_task_pedals')
        self.lock_file = open('/tmp/nam_usb_task_pedals.lock', 'w')
        fcntl.flock(self.lock_file, fcntl.LOCK_EX | fcntl.LOCK_NB)
        self.offsets = RecordingOffsets(self) if self.declare_parameter('randomization', True).value else None
        self.device = None
        self.retry_at = 0.0
        self.center = CenterPress()
        self.pressed = set()
        self.source = ''
        self.source_at = 0.0
        self.status = None
        self.pending_pose = None
        self.stop_requested_at = None
        self.record_snapshot = (None, 0.0)
        self.record_halt = threading.Event()
        self.rosbridge_url = self.declare_parameter('rosbridge_url', 'ws://127.0.0.1:7090').value
        self.grasp_client = self.create_client(Trigger, '/hand_preset_controller/get_grasp_poses')
        self.source_client = self.create_client(SetBool, '/set_source')
        self.control_publisher = self.create_publisher(ControlModeCommand, '/control/command', 10)
        profile = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(String, '/source', self.on_source, profile)
        self.create_subscription(ControlModeStatus, '/control/status', self.on_status, profile)
        self.trigger = self.create_publisher(String, '/leader/joystick_controller/tact_trigger', 10)
        self.trajectory_publishers = {}
        self.targets = {}
        self.record_hands = []
        root = Path(get_package_share_directory('ffw_bringup'))
        data = json.loads((root / 'config/ffw_sh5_rev1_follower/task_initial_pose_provenance.json').read_text())
        presets = yaml.safe_load((root / 'config/common/hand_presets.yaml').read_text())
        for side, task in [('right', '905'), ('left', '943')]:
            groups = data['tasks'][task]['groups']
            arm_topic = f'/leader/joint_trajectory_command_broadcaster_{side}/joint_trajectory'
            hand_topic = f'/leader/joint_trajectory_command_broadcaster_{side}_hand/joint_trajectory'
            arm = groups[arm_topic]
            hand = groups[hand_topic]
            # Record starts with both hands at parallel grasp curl 0%.
            hand_positions = record_hand_positions(side, hand, presets)
            self.targets[side] = [(arm_topic, arm['joint_names'], arm['initial_command_median'])]
            hand_target = (hand_topic, hand['joint_names'], hand_positions)
            self.record_hands.append(hand_target)
            if side == 'right':
                self.stop_hand = (hand_topic, hand['joint_names'],
                                  record_hand_positions(side, hand, presets, '3finger'))
            for topic, names, positions in self.targets[side] + [hand_target]:
                if len(names) != len(positions):
                    raise ValueError('Pose joint count mismatch')
                self.trajectory_publishers[topic] = self.create_publisher(JointTrajectory, topic, 10)
        self.record_thread = threading.Thread(target=self.read_recording_status, daemon=True)
        self.record_thread.start()
        self.create_timer(0.01, self.poll)
        self.get_logger().info('Pedals ready: C=905 right arm, curl 100%; A=943 left arm, curl 0%. B=both arms init, both hands at parallel curl 0%, record then right teleop / save / cancel')

    def on_source(self, msg):
        self.source = msg.data
        self.source_at = time.monotonic()

    def on_status(self, msg):
        self.status = msg

    def read_recording_status(self):
        # The recording message package lives in Cyclo, not the worker overlay.
        # Use its existing rosbridge transport; never guess toggle state locally.
        while not self.record_halt.is_set():
            connection = None
            try:
                connection = websocket.create_connection(self.rosbridge_url, timeout=1)
                connection.send(json.dumps({'op': 'subscribe', 'topic': '/data/recording/status',
                                            'type': 'interfaces/msg/RecordingStatus', 'throttle_rate': 100}))
                while not self.record_halt.is_set():
                    try:
                        message = json.loads(connection.recv())
                    except websocket.WebSocketTimeoutException:
                        continue
                    if message.get('topic') == '/data/recording/status':
                        status = message.get('msg', {})
                        # Camera-monitor-only messages carry a default READY phase.
                        if (status.get('camera_monitor_names')
                                and not status.get('task_info', {}).get('task_name')
                                and not status.get('current_task_instruction')
                                and not any(status.get(key) for key in (
                                    'subtask_count', 'used_storage_size', 'total_storage_size',
                                    'used_cpu', 'used_ram_size', 'total_ram_size'))):
                            continue
                        phase = status.get('record_phase')
                        if isinstance(phase, int):
                            self.record_snapshot = (phase, time.monotonic())
            except (OSError, ValueError, websocket.WebSocketException):
                pass
            finally:
                if connection is not None:
                    connection.close()
            self.record_halt.wait(1)

    def record_event(self, event):
        if not event:
            return
        now = time.monotonic()
        phase, stamp = self.record_snapshot
        if event == 'left':
            if self.pending_pose and self.pending_pose['side'] == 'hands' and self.pending_pose['stage'] != 'restoring':
                self.pending_pose['record_after'] = False
                self.finish_pose(now)
            if phase == 1 and now - stamp <= 2.0 and self.stop_requested_at is None:
                self.stop_requested_at = now
            self.trigger.publish(String(data=event))
            self.get_logger().info('Recording cancel')
            return
        if phase is None or now - stamp > 2.0:
            self.get_logger().warning('Waiting for fresh recording status')
            return
        if self.stop_requested_at is not None:
            return
        if phase == 1:  # RecordingStatus.RECORDING
            self.stop_requested_at = now
            self.trigger.publish(String(data='right'))
            self.get_logger().info('Recording save/stop')
        elif phase == 0:  # RecordingStatus.READY
            self.pose('hands')
        else:
            self.get_logger().warning('Recording backend is busy')

    def check_record_stop(self, now):
        requested = self.stop_requested_at
        if requested is None:
            return
        phase, stamp = self.record_snapshot
        if now - requested > 10.0:
            self.stop_requested_at = None
            self.get_logger().warning('Recording stop not confirmed in time to disable following')
        elif (stamp > requested and now - stamp <= 2.0 and phase in (0, 2)
              and self.pending_pose is None):
            if self.status is None:
                return
            self.control_publisher.publish(ControlModeCommand(
                transition_id=time.monotonic_ns(),
                control_mode=self.status.active_control_mode, enabled_arms='none',
                preset_target_arm='none', initial_pose_target_arm='none',
                left_preset_id=self.status.left_preset_id,
                right_preset_id=self.status.right_preset_id))
            self.pose('record_stop')
            if self.pending_pose is not None:
                self.stop_requested_at = None
                self.get_logger().info('Recording ended; following disabled; right hand to 3finger curl 0%')

    def pose(self, side):
        now = time.monotonic()
        if self.pending_pose is not None:
            self.get_logger().warning('Pose motion still in progress')
            return
        if now - self.source_at > 2.0 or self.status is None:
            self.get_logger().warning('Waiting for current robot control state')
            return
        if self.source not in ('teleop', 'model_action'):
            self.get_logger().warning('Waiting for control source transition')
            return
        grasp_future = None
        if side not in ('hands', 'record_stop'):
            if not self.grasp_client.service_is_ready():
                self.get_logger().error('Current hand preset service unavailable')
                return
            grasp_future = self.grasp_client.call_async(Trigger.Request())
        if side == 'hands':
            targets = list(self.targets['left']) + list(self.targets['right']) + self.record_hands
        elif side == 'record_stop':
            targets = [self.stop_hand]
        else:
            targets = list(self.targets[side])
        self.pending_pose = {
            'targets': targets, 'record_after': side == 'hands',
            'side': side, 'restore_teleop': True, 'start_right': False,
            'grasp_future': grasp_future,
            'status': self.status, 'stage': 'waiting',
            'deadline': now + CONTROL_SOURCE_TIMEOUT_SEC,
        }
        if self.source == 'teleop':
            if not self.source_client.service_is_ready():
                self.pending_pose = None
                self.get_logger().error('Control source service unavailable')
                return
            future = self.source_client.call_async(SetBool.Request(data=False))
            self.pending_pose['future'] = future
        self.update_pose(now)

    def update_pose(self, now):
        motion = self.pending_pose
        if motion is None:
            return
        stage = motion['stage']
        if stage == 'waiting':
            grasp_future = motion.get('grasp_future')
            if grasp_future is not None:
                if not grasp_future.done():
                    if now >= motion['deadline']:
                        self.get_logger().error('Timed out reading current hand preset')
                        self.finish_pose(now)
                    return
                try:
                    response = grasp_future.result()
                    if not response.success:
                        raise RuntimeError(response.message)
                    poses = json.loads(response.message)
                    side = motion['side']
                    hand = poses[side]
                    topic = f"/leader/joint_trajectory_command_broadcaster_{side}_hand/joint_trajectory"
                    positions = hand['release_positions' if side == 'left' else 'positions']
                    if (not positions or len(positions) != len(hand['joint_names'])
                            or not all(map(math.isfinite, positions))):
                        raise ValueError(f'Invalid {side} hand preset positions')
                    motion['targets'].append((topic, hand['joint_names'], positions))
                    motion['grasp_future'] = None
                except Exception as error:
                    self.get_logger().error('Current hand preset unavailable: ' + str(error))
                    self.finish_pose(now)
                    return
            future = motion.get('future')
            if future is not None:
                if not future.done():
                    if now >= motion['deadline']:
                        self.get_logger().error('Timed out requesting direct joint source')
                        self.finish_pose(now)
                    return
                try:
                    response = future.result()
                    if not response.success:
                        raise RuntimeError(response.message)
                except Exception as error:
                    self.get_logger().error('Pose source handoff failed: ' + str(error))
                    self.pending_pose = None
                    return
            if self.source != 'model_action' or self.status.active_control_mode != 1:
                if now >= motion['deadline']:
                    self.get_logger().error('Direct joint mode did not become ready')
                    self.finish_pose(now)
                return
            motion['stage'] = stage = 'preparing'
            motion['deadline'] = now + 10.0

        if stage == 'preparing':
            if self.source != 'model_action' or self.status.active_control_mode != 1:
                if self.offsets:
                    self.offsets.stop()
                self.pending_pose = None
                return
            if motion['record_after']:
                phase, stamp = self.record_snapshot
                if phase != 0 or now - stamp > 2.0:
                    self.get_logger().warning('Recording state changed before init pose')
                    self.finish_pose(now)
                    return
                if self.offsets:
                    try:
                        if now >= motion['deadline']:
                            raise ValueError('Recording offsets timed out')
                        if not self.offsets.step(now):
                            return
                    except ValueError as error:
                        self.get_logger().warning(str(error))
                        self.finish_pose(now)
                        return
                    self.offsets.stop()
            for topic, names, positions in motion['targets']:
                msg = JointTrajectory(joint_names=names)
                msg.points = [JointTrajectoryPoint(
                    positions=positions, time_from_start=Duration(sec=3))]
                self.trajectory_publishers[topic].publish(msg)
            motion['stage'] = 'moving'
            motion['ready_at'] = now + 3.2
            motion['deadline'] = now + 8.0
            self.get_logger().info(
                'Moving both arms to init poses and setting both hands to parallel curl 0% before recording' if motion['record_after'] else
                'Moving right hand to 3finger curl 0%' if motion['side'] == 'record_stop' else
                'Moving right arm and right hand at curl 100%' if motion['side'] == 'right' else
                'Moving left arm and left hand at curl 0%')
        elif stage == 'moving':
            if self.source != 'model_action':
                if self.offsets:
                    self.offsets.stop()
                self.get_logger().warning('Task pose interrupted by control source change')
                self.pending_pose = None
                return
            if now >= motion['ready_at']:
                if not motion['record_after']:
                    self.finish_pose(now)
                else:
                    phase, stamp = self.record_snapshot
                    if phase == 0 and now - stamp <= 2.0:
                        self.trigger.publish(String(data='right'))
                        self.get_logger().info('Init pose motion completed; recording start requested')
                        motion['record_after'] = False
                        motion['stage'] = 'starting_recording'
                        motion['deadline'] = now + RECORD_START_TIMEOUT_SEC
                        return
                    else:
                        self.get_logger().warning('Recording state changed; start cancelled')
                    motion['record_after'] = False
                    self.finish_pose(now)
        elif stage == 'starting_recording':
            if self.source != 'model_action':
                self.pending_pose = None
                return
            phase, stamp = self.record_snapshot
            if phase == 1 and now - stamp <= 2.0:
                if self.offsets:
                    self.offsets.index += 1
                motion['start_right'] = True
                self.finish_pose(now)
            elif now >= motion['deadline']:
                self.get_logger().warning('Recording start not confirmed; restoring control')
                self.finish_pose(now)
        elif stage == 'restoring':
            future = motion['future']
            if future.done() and self.source == 'teleop':
                try:
                    if not future.result().success:
                        raise RuntimeError(future.result().message)
                except Exception as error:
                    self.get_logger().error('Teleoperation restore failed: ' + str(error))
                    self.pending_pose = None
                    return
                previous = motion['status']
                command = ControlModeCommand(
                    transition_id=time.monotonic_ns(),
                    control_mode=1 if motion['start_right'] else previous.active_control_mode,
                    enabled_arms='right' if motion['start_right'] else 'none',
                    preset_target_arm='none', initial_pose_target_arm='none',
                    left_preset_id=previous.left_preset_id,
                    right_preset_id=previous.right_preset_id)
                self.control_publisher.publish(command)
                self.get_logger().info('Task pose complete; teleoperation source restored' +
                                       ('; right arm/hand following; left arm held' if motion['start_right'] else '; both arms paused'))
                self.pending_pose = None
            elif now >= motion['deadline']:
                self.get_logger().error('Timed out restoring teleoperation source')
                self.pending_pose = None

    def finish_pose(self, now):
        if self.offsets:
            self.offsets.stop()
        motion = self.pending_pose
        motion['record_after'] = False
        if motion['restore_teleop'] and self.source_client.service_is_ready():
            motion['future'] = self.source_client.call_async(SetBool.Request(data=True))
            motion['stage'] = 'restoring'
            motion['deadline'] = now + CONTROL_SOURCE_TIMEOUT_SEC
        else:
            self.pending_pose = None

    def disconnect(self):
        if self.offsets and self.pending_pose and self.pending_pose.get('record_after'):
            self.finish_pose(time.monotonic())
        if self.device is not None:
            os.close(self.device)
        self.device = None
        self.center = CenterPress()
        self.pressed.clear()
        self.retry_at = time.monotonic() + 1.0

    def poll(self):
        now = time.monotonic()
        self.update_pose(now)
        self.check_record_stop(now)
        if self.device is None:
            if now < self.retry_at:
                return
            try:
                self.device = os.open('/dev/input/by-id/usb-PCsensor_FootSwitch-event-kbd', os.O_RDONLY | os.O_NONBLOCK)
                self.get_logger().info('USB footswitch connected')
            except OSError:
                self.retry_at = now + 1.0
                return
        try:
            while True:
                try:
                    data = os.read(self.device, struct.calcsize('llHHi') * 64)
                except BlockingIOError:
                    break
                if not data:
                    self.disconnect()
                    return
                for _, _, kind, code, value in struct.iter_unpack('llHHi', data):
                    if kind == 0 and code == 3:  # SYN_DROPPED: discard uncertain gestures.
                        self.disconnect()
                        return
                    if kind != 1 or value == 2:
                        continue
                    if value == 1 and code not in self.pressed:
                        self.pressed.add(code)
                        if code == 48:
                            self.center.press(now)
                        elif code in (30, 46):
                            self.pose('left' if code == 30 else 'right')
                    elif value == 0:
                        self.pressed.discard(code)
                        if code == 48:
                            self.record_event(self.center.release(now))
            self.record_event(self.center.tick(now))
        except OSError as error:
            self.get_logger().warning('USB footswitch disconnected: ' + str(error))
            self.disconnect()


def main(args=None):
    rclpy.init(args=args)
    node = TaskPedals()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.record_halt.set()
        node.record_thread.join(timeout=2)
        node.disconnect()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == '__main__':
    main()
