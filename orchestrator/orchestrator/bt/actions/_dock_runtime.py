"""On-demand SG2 docking. The editor and loader never start actuators."""

from concurrent.futures import ThreadPoolExecutor
import os
import threading
import time

from action_msgs.msg import GoalStatusArray
from geometry_msgs.msg import Twist
from rclpy.qos import DurabilityPolicy, QoSProfile

from orchestrator.bt.bt_core import NodeStatus
from shared.docking.control import Controller, check_clear
from shared.docking.geometry import check
from shared.docking.sensors import Sensors, stamp, stopped
from shared.docking.targets import locate


class DockRuntime:
    def __init__(self, action):
        self.node, self.record = action.node, action.record
        self.timeout, self.topics = action.timeout, action.topics
        self.log_error = action.log_error
        self.pub = self.sensors = self.worker = self.job = None
        self.nav = {}
        self.watch = None
        self.lock = threading.Condition()
        self.after_stop = 0.0

    def start(self):
        check(os.getenv('CYCLO_DOCK_MOTION') == 'enabled', 'Dock motion disabled by deployment')
        self.radius = float(os.getenv('CYCLO_DOCK_RADIUS_M', '0'))
        check(0.25 <= self.radius <= 1.5, 'Set measured CYCLO_DOCK_RADIUS_M')
        topics, types = self.topics['topic_map'], self.topics['topic_type_map']
        check(
            topics.get('leader_mobile') == '/cmd_vel'
            and types.get('leader_mobile') == 'geometry_msgs/msg/Twist'
            and any(
                t == '/odom' and types.get(k) == 'nav_msgs/msg/Odometry'
                for k, t in topics.items()
                if k.startswith('follower_')
            ),
            'Unsupported base',
        )
        self.control = Controller(self.record['settings'])
        self.start_time = time.monotonic()
        self.last = self.expires = self.last_tick = 0
        self.acquired = self.fine = False
        self.sensors = Sensors(self.node, self.record['kind'])
        self.nav.clear()
        for action in ('navigate_to_pose', 'navigate_through_poses', 'follow_path'):

            def status(msg, key=action):
                self.nav[key] = any(s.status in (1, 2, 3) for s in msg.status_list)

            self.sensors.subs.append(
                self.node.create_subscription(
                    GoalStatusArray,
                    '/' + action + '/_action/status',
                    status,
                    QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL),
                )
            )
        self.worker = ThreadPoolExecutor(max_workers=1)
        self.pub = self.node.create_publisher(Twist, '/cmd_vel', 1)
        self.shutdown = False
        self.watch = threading.Thread(target=self.watchdog, daemon=True)
        self.watch.start()

    def watchdog(self):
        with self.lock:
            while not self.shutdown:
                if not self.expires:
                    self.lock.wait()
                    continue
                remaining = self.expires - time.monotonic()
                if remaining > 0:
                    self.lock.wait(remaining)
                else:
                    self.brake()

    def brake(self):
        with self.lock:
            if self.pub and self.expires:
                self.pub.publish(Twist())
                self.expires = 0
                # Wait through SG2's ten-sample odometry window at 100 Hz.
                self.after_stop = self.sensors.now() + 0.10

    def step(self):
        now = time.monotonic()
        check(now - self.start_time < self.timeout, 'Dock timeout')
        check(not any(self.nav.values()), 'Navigation still active')
        data = self.sensors
        if self.last_tick and now - self.last_tick > 0.25:
            self.brake()
            self.control.reset()
        self.last_tick = now
        try:
            odom = data.recent('odom', 0.3)
            scan, points = data.scan()
            if not self.acquired:
                check(now - self.start_time > 0.55 and stopped(odom), 'Wait for stationary base')
            with self.lock:
                active = self.active_cmd if self.expires else None
                after_stop = self.after_stop
            if active is not None:
                check_clear(points, self.radius, active)
                return False
            if after_stop and (
                min(stamp(odom), stamp(scan)) <= after_stop or not stopped(odom)
            ):
                return False
            if self.job is not None and data.now() - self.last > 0.5:
                raise ValueError('Registration deadline expired')
            if self.job is None:
                if self.record['kind'] == 'LidarDock' and stamp(scan) <= max(self.last, after_stop):
                    return False
                frame = data.frame(scan=(scan, points))
                if frame['stamp'] > max(self.last, after_stop):
                    self.last = frame['stamp']
                    self.job = self.worker.submit(locate, self.record, frame, not self.fine)
                return False
            if not self.job.done():
                return False
            job, self.job = self.job, None
            pose, quality = job.result()
            age = data.now() - self.last
            check(-0.03 <= age < 0.5, 'Expired sensor frame')
        except ValueError as exc:
            self.brake()
            self.control.reset()
            if self.acquired or (self.job and data.now() - self.last > 0.5):
                raise
            if now - self.start_time > min(8.0, self.timeout):
                raise ValueError('Acquisition failed: ' + str(exc)) from exc
            return False
        approach = quality.get('approach', False)
        if not approach and not self.fine:
            self.control.reset()
            self.fine = True
        cmd, done = self.control.update(pose, self.last, stopped(odom), approach)
        check_clear(points, self.radius, cmd)
        self.acquired = True
        if not cmd.any():
            self.brake()
            return done
        msg = Twist()
        msg.linear.x, msg.linear.y, msg.angular.z = map(float, cmd)
        with self.lock:
            ttl = min(
                0.5 - (data.now() - self.last),
                0.35 - (data.now() - stamp(scan)),
                0.3 - (data.now() - stamp(odom)),
            )
            check(ttl > 0.025, 'Feedback expired during processing')
            self.active_cmd = cmd
            self.expires = time.monotonic() + min(self.control.duration, ttl)
            self.pub.publish(msg)
            self.lock.notify()
        return False

    def tick(self):
        try:
            if self.sensors is None:
                self.start()
            if not self.step():
                return NodeStatus.RUNNING
            result = NodeStatus.SUCCESS
        except Exception as exc:
            self.log_error(str(exc))
            result = NodeStatus.FAILURE
        self.reset()
        return result

    def reset(self):
        self.brake()
        if self.watch:
            with self.lock:
                self.shutdown = True
                self.lock.notify()
            self.watch.join()
            self.watch = None
        if self.worker:
            self.worker.shutdown(wait=False, cancel_futures=True)
            self.job = self.worker = None
        if self.sensors:
            self.sensors.close()
            self.sensors = None
        if self.pub:
            self.node.destroy_publisher(self.pub)
            self.pub = None
