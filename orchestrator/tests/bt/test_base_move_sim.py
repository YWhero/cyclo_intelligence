"""Run a real waypoint BT against simulated odometry, with no robot network."""

import math
import time

import rclpy
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node

from orchestrator.bt.bt_core import NodeStatus
from orchestrator.bt.bt_nodes_loader import TreeLoader
from orchestrator.bt.node_registry import build_registry, validate_registry


def test_waypoint_base_move_task_runs_with_simulated_odometry():
    rclpy.init()
    executor = SingleThreadedExecutor()
    task_node = Node('base_move_test_task')
    simulator = Node('base_move_test_simulator')
    commands = []
    pose = [0., 0., 0.]
    motion = Twist()
    last = time.monotonic()

    def command_callback(msg):
        nonlocal motion
        motion = msg
        commands.append((msg.linear.x, msg.linear.y, msg.angular.z))

    simulator.create_subscription(Twist, '/cmd_vel', command_callback, 10)
    odom_pub = simulator.create_publisher(Odometry, '/odom', 10)

    def step_simulator():
        nonlocal last
        now = time.monotonic()
        dt, last = min(now - last, .05), now
        forward, left, spin = motion.linear.x, motion.linear.y, motion.angular.z
        pose[0] += (forward * math.cos(pose[2]) - left * math.sin(pose[2])) * dt
        pose[1] += (forward * math.sin(pose[2]) + left * math.cos(pose[2])) * dt
        pose[2] += spin * dt
        odom = Odometry()
        odom.header.frame_id = 'odom'
        odom.header.stamp = simulator.get_clock().now().to_msg()
        odom.pose.pose.position.x, odom.pose.pose.position.y = pose[:2]
        odom.pose.pose.orientation.z = math.sin(pose[2] / 2)
        odom.pose.pose.orientation.w = math.cos(pose[2] / 2)
        odom.twist.twist = motion
        odom_pub.publish(odom)

    simulator.create_timer(.02, step_simulator)
    xml = '''<root main_tree_to_execute="MainTree"><BehaviorTree ID="MainTree">
      <Sequence name="WaypointTask">
        <BaseMove name="W" direction="W" distance_m="0.12"/>
        <BaseMove name="S" direction="S" distance_m="0.12"/>
        <BaseMove name="Q" direction="Q" distance_m="0.08"/>
        <BaseMove name="E" direction="E" distance_m="0.08"/>
        <BaseMove name="A" direction="A" angle_deg="20"/>
        <BaseMove name="D" direction="D" angle_deg="20"/>
      </Sequence></BehaviorTree></root>'''
    try:
        registry = build_registry()
        assert 'BaseMove' in registry
        assert not validate_registry(registry)
        task = TreeLoader(task_node).load_tree_from_string(xml)
        result = [None]

        def tick_task():
            if result[0] is None:
                status = task.tick()
                if status != NodeStatus.RUNNING:
                    task.reset()
                    result[0] = status

        task_node.create_timer(1 / 30, tick_task)
        executor.add_node(task_node)
        executor.add_node(simulator)
        deadline = time.monotonic() + 25
        while result[0] is None and time.monotonic() < deadline:
            executor.spin_once(timeout_sec=.1)
        assert result[0] == NodeStatus.SUCCESS
        assert any(x > 0 for x, _, _ in commands)
        assert any(x < 0 for x, _, _ in commands)
        assert any(y > 0 for _, y, _ in commands)
        assert any(y < 0 for _, y, _ in commands)
        assert any(z > 0 for _, _, z in commands)
        assert any(z < 0 for _, _, z in commands)
        assert commands[-1] == (0., 0., 0.)
    finally:
        executor.remove_node(task_node)
        executor.remove_node(simulator)
        executor.shutdown()
        task_node.destroy_node()
        simulator.destroy_node()
        rclpy.shutdown()
