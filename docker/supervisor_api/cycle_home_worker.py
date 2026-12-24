"""Stop policy output, then execute and confirm the configured SH5 home pose."""
import math
import os
import signal
import sys
import time
from pathlib import Path
import xml.etree.ElementTree as ET

from cycle_home import CANCEL, PROFILES, TASK_PROFILES, STATE
import json


HAND_EXTRA_LIMIT_MARGIN = 0.10  # radians beyond the recorded profile tolerance


# SH5 feedback can exceed the described upper stop. Only accept this for
# inward recovery. A future target lets the controller interpolate from feedback.
HEAD_RECOVERY_UPPER = 0.83


class Home:
    def __init__(self, robot_type, pose='Task905'):
        import rclpy
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import JointState
        from std_msgs.msg import Bool
        from interfaces.msg import InferenceStatus
        self.robot_type = robot_type
        self.pose = pose
        self.profile = json.loads(json.dumps(TASK_PROFILES[pose]))
        self.node = rclpy.create_node('inference_cycle_home')
        self.parent = os.getppid()
        self.cancelled = False
        self.states = {}
        self.state_at = 0
        self.phase = None
        self.goals = []
        self.result_futures = []
        self.pending_goals = []
        self.motion_deadline = 0
        self.clients = []
        self.publisher = self.node.create_publisher(Bool, '/control/model_active', 10)
        self.node.create_timer(.1, lambda: self.publisher.publish(Bool(data=True)))
        self.node.create_subscription(JointState, '/joint_states', self.on_state, qos_profile_sensor_data)
        self.node.create_subscription(InferenceStatus, '/task/inference_status', self.on_phase, 10)
        self.node.create_subscription(Bool, '/control/bringdown_active',
                                      lambda m: setattr(self, 'cancelled', self.cancelled or m.data), 10)
        signal.signal(signal.SIGTERM, lambda *_: setattr(self, 'cancelled', True))

    def on_state(self, msg):
        if len(msg.name) == len(msg.position) and len(set(msg.name)) == len(msg.name):
            self.states = dict(zip(msg.name, msg.position))
            self.state_at = time.monotonic()

    def on_phase(self, msg):
        self.phase = msg

    def stage(self, text, status='running'):
        temp = STATE.with_suffix('.tmp')
        temp.write_text(json.dumps(dict(status=status, stage=text, robot_type=self.robot_type, pose=self.pose)))
        temp.replace(STATE)

    def check(self):
        if self.goals and time.monotonic() - self.state_at > 1:
            raise RuntimeError('Joint feedback became stale during Cycle Home')
        if self.goals and self.phase.inference_phase not in (0, 3):
            raise RuntimeError('Inference restarted during Cycle Home')
        if self.cancelled or CANCEL.exists() or os.getppid() != self.parent:
            raise RuntimeError('Cycle Home cancelled')

    def spin(self):
        import rclpy
        self.check()
        rclpy.spin_once(self.node, timeout_sec=.02)

    def wait(self, predicate, seconds, label):
        deadline = time.monotonic() + seconds
        while not predicate():
            if time.monotonic() > deadline:
                raise RuntimeError(label + ' timed out')
            self.spin()
        self.check()

    def future(self, future, seconds, label):
        self.wait(future.done, seconds, label)
        result = future.result()
        if result is None:
            raise RuntimeError(label + ' returned no response')
        return result

    def call(self, typ, name, request):
        client = self.node.create_client(typ, name)
        try:
            self.wait(client.service_is_ready, 5, name)
            return self.future(client.call_async(request), 20, name)
        finally:
            self.node.destroy_client(client)

    def stop(self):
        from interfaces.srv import SendCommand, InferenceCommand
        self.wait(lambda: self.phase is not None, 5, 'Inference status')
        if self.phase.robot_type != self.robot_type:
            raise RuntimeError('Selected robot differs from the active robot')
        if self.phase.inference_phase == 1:
            raise RuntimeError('Wait for model loading to finish before Cycle Home')
        if self.phase.inference_phase != 0:
            req = SendCommand.Request()
            req.command = SendCommand.Request.STOP_INFERENCE
            req.task_info.task_type = 'inference'
            response = self.call(SendCommand, '/task/command', req)
            if not response.success:
                raise RuntimeError('Cannot stop inference: ' + response.message)
        # Stop every advertised common backend, including Rho, before moving.
        # An existing backend must acknowledge STOP; an absent backend is idle.
        services = dict(self.node.get_service_names_and_types())
        for name, types in services.items():
            if not name.endswith('/inference_command') or 'interfaces/srv/InferenceCommand' not in types:
                continue
            req = InferenceCommand.Request()
            req.command = InferenceCommand.Request.STOP
            response = self.call(InferenceCommand, name, req)
            if not response.success:
                raise RuntimeError('Cannot stop ' + name + ': ' + response.message)
        self.wait(lambda: self.phase.inference_phase in (0, 3), 5, 'Inference stop confirmation')

    def preflight(self):
        from rcl_interfaces.srv import GetParameters
        from rclpy.action import ActionClient
        from control_msgs.action import FollowJointTrajectory
        self.wait(lambda: time.monotonic() - self.state_at < .5, 5, 'Fresh joint feedback')
        reply = self.call(GetParameters, '/robot_state_publisher/get_parameters',
                          GetParameters.Request(names=['robot_description']))
        root = ET.fromstring(reply.values[0].string_value)
        limits = {joint.attrib['name']: joint.find('limit').attrib for joint in root.findall('joint')
                  if joint.find('limit') is not None}
        self.hand_limits = {}
        self.head_limits = {}
        for group in self.profile['groups']:
            for index, (name, target) in enumerate(zip(group['joint_names'], group['target'])):
                value = self.states.get(name, float('nan'))
                limit = limits.get(name, {})
                lower, upper = float(limit.get('lower', 'nan')), float(limit.get('upper', 'nan'))
                margin = group['tolerance']
                if name.startswith('finger_'):
                    margin += HAND_EXTRA_LIMIT_MARGIN
                    self.hand_limits[name] = (lower, upper, margin)
                # The SH5 task presets use a calibrated pitch above the legacy URDF stop.
                task_pitch = name == 'head_joint1' and target == 0.78 and math.isclose(upper, 0.6951, abs_tol=1e-6)
                target_upper = target if task_pitch else upper
                feedback_upper = upper + margin
                if name == 'head_joint1':
                    feedback_upper = max(feedback_upper, HEAD_RECOVERY_UPPER)
                    self.head_limits[name] = (lower - margin, upper, feedback_upper)
                if (not all(map(math.isfinite, (value, target, lower, upper))) or lower >= upper
                        or not lower - margin <= value <= feedback_upper
                        or not lower - margin <= target <= target_upper + margin):
                    raise RuntimeError('Invalid feedback, target or joint limits: ' + name)
                group['target'][index] = min(target_upper, max(lower, target))
            client = ActionClient(self.node, FollowJointTrajectory, group['action'])
            self.clients.append(client)
            self.wait(client.server_is_ready, 5, group['action'])

    def move(self):
        from builtin_interfaces.msg import Duration
        from control_msgs.action import FollowJointTrajectory
        from trajectory_msgs.msg import JointTrajectoryPoint
        self.check()
        if time.monotonic() - self.state_at > .5:
            raise RuntimeError('Joint feedback became stale before movement')
        # Smooth cubic trajectories with zero endpoint velocity, limited to
        # 0.25 rad/s (arms/head), 0.35 rad/s (hands), 0.025 m/s (lift).
        starts = self.states.copy()
        for name, (lower, upper, margin) in self.hand_limits.items():
            value = starts.get(name, float('nan'))
            if not lower - margin <= value <= upper + margin:
                raise RuntimeError('Invalid feedback, target or joint limits: ' + name)
            starts[name] = min(upper, max(lower, value))
        for name, (lower, _, feedback_upper) in self.head_limits.items():
            if not lower <= starts.get(name, float('nan')) <= feedback_upper:
                raise RuntimeError('Invalid head feedback: ' + name)
        duration = 5.
        for group in self.profile['groups']:
            speed = .025 if group['joint_names'] == ['lift_joint'] else .35 if group['joint_names'][0].startswith('finger_') else .25
            duration = max(duration, *(1.5 * abs(self.states[n] - v) / speed for n, v in zip(group['joint_names'], group['target'])))
        if duration > 60:
            raise RuntimeError('Home movement exceeds the configured duration limit')
        self.motion_deadline = time.monotonic() + duration + 8 + 5 * len(self.clients)
        for client, group in zip(self.clients, self.profile['groups']):
            goal = FollowJointTrajectory.Goal()
            goal.trajectory.joint_names = group['joint_names']
            points = [(0, [starts[n] for n in group['joint_names']]), (duration, group['target'])]
            for name in group['joint_names']:
                if name in self.head_limits:
                    low, upper, feedback_upper = self.head_limits[name]
                    current = self.states.get(name, float('nan'))
                    if not low <= current <= feedback_upper or time.monotonic() - self.state_at > .5:
                        raise RuntimeError('Invalid or stale head feedback: ' + name)
                    if max(starts[name], current) > upper:
                        points = [(duration, group['target'])]
            for seconds, positions in points:
                point = JointTrajectoryPoint()
                point.positions = [float(v) for v in positions]
                point.velocities = [0.] * len(positions)
                point.time_from_start = Duration(sec=int(seconds), nanosec=int((seconds % 1) * 1e9))
                goal.trajectory.points.append(point)
            pending = client.send_goal_async(goal)
            self.pending_goals.append(pending)
            handle = self.future(pending, 5, group['action'])
            if not handle.accepted:
                raise RuntimeError('Home goal rejected: ' + group['action'])
            self.goals.append(handle)
            self.result_futures.append(handle.get_result_async())
        for future in self.result_futures:
            result = self.future(future, max(1, self.motion_deadline - time.monotonic()), 'Home movement')
            if result.status != 4 or result.result.error_code != 0:
                raise RuntimeError('Home movement failed: ' + result.result.error_string)
        self.wait(lambda: time.monotonic() - self.state_at < .3, 3, 'Final joint feedback')
        for group in self.profile['groups']:
            if any(not math.isfinite(self.states.get(n, float('nan'))) or abs(self.states[n] - v) > group['tolerance']
                   for n, v in zip(group['joint_names'], group.get('measured', group['target']))):
                raise RuntimeError('Home position not confirmed: ' + group['action'])

    def cancel_goals(self):
        import rclpy
        cancelled = set()
        # Also drain goal requests that timed out before their acceptance reply.
        # An accepted late reply must not leave an untracked trajectory running.
        while time.monotonic() < self.motion_deadline:
            for pending in self.pending_goals:
                if pending.done() and not pending.exception():
                    handle = pending.result()
                    if handle and handle.accepted and id(handle) not in cancelled:
                        handle.cancel_goal_async()
                        cancelled.add(id(handle))
            if all(p.done() for p in self.pending_goals) and all(f.done() for f in self.result_futures):
                # Any late goal without a tracked result keeps the lease until
                # the finite movement deadline; its cancel may still be pending.
                if len(cancelled) <= len(self.result_futures):
                    return
            rclpy.spin_once(self.node, timeout_sec=.05)

    def run(self):
        self.stage('Stopping inference')
        self.stop()
        self.stage('Checking home pose and controllers')
        self.preflight()
        # Returning home invalidates a previously prepared Task943 posture.
        prepared = Path('/dev/shm/cyclo-vitacformer-prepared.json')
        prepared.write_text(json.dumps({'status': 'unprepared', 'stage': 'Cycle Home changed the robot pose'}))
        self.stage(f'Returning to the {self.pose} recorded start pose')
        self.move()
        self.stage(f'{self.pose} start pose reached; inference is stopped', 'ready')


def main():
    import rclpy
    rclpy.init()
    home = Home(sys.argv[1], sys.argv[2] if len(sys.argv) > 2 else 'Task905')
    try:
        home.run()
    except Exception as exc:
        home.cancel_goals()
        home.stage(str(exc), 'failed')
        raise
    finally:
        home.node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
