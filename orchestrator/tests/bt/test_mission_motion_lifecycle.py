"""Motion parsing and lazy ROS resources, run only in the isolated test container."""
import base64
import json
import time
from types import SimpleNamespace

import pytest
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState

from orchestrator.bt.actions.joint_control import JointControl
from orchestrator.bt.actions.base_move import BaseMove
from orchestrator.bt.actions.arm_state_gate import ArmStateGate
from orchestrator.bt.actions import arm_trajectory_replay as replay
from orchestrator.bt.bt_core import NodeStatus


@pytest.fixture
def node():
    rclpy.init()
    instance = Node('mission_resource_test')
    yield instance
    instance.destroy_node()
    rclpy.shutdown()


def config():
    return {
        'topic_map': {**{f'leader_{g}': f'/test/{g}/command' for g, _ in replay.GROUPS},
                      'follower_joints': '/test/feedback'},
        'topic_type_map': {**{f'leader_{g}': 'trajectory_msgs/msg/JointTrajectory' for g, _ in replay.GROUPS},
                           'follower_joints': 'sensor_msgs/msg/JointState'},
        'joint_order': {f'leader_{g}': list(names) for g, names in replay.GROUPS},
    }


def test_joint_control_is_idle_until_tick_and_releases_on_success(node):
    action = JointControl(node, groups='arm_left', positions=','.join(['0'] * 7),
                          duration=.1, topic_config=config())
    assert not action.joint_state_subscriptions
    assert all(ch['pub'] is None for ch in action._channels)
    assert action.tick() == NodeStatus.RUNNING
    assert len(action.joint_state_subscriptions) == 1
    state = JointState(name=list(replay.ARM_GROUPS[0][1]), position=[0.] * 7)
    deadline = time.monotonic() + 2.
    while time.monotonic() < deadline:
        action._joint_state_callback('/test/feedback', state)
        status = action.tick()
        if status != NodeStatus.RUNNING:
            break
        time.sleep(.01)
    assert status == NodeStatus.SUCCESS
    assert not action.joint_state_subscriptions
    assert all(ch['pub'] is None for ch in action._channels)
    action.reset()


def test_base_move_does_not_start_an_executor_when_tree_is_loaded(node):
    action = BaseMove(node)
    assert action._transport_node is None
    assert action._pub is None
    action.reset()
    assert action._transport_node is None


def test_gate_subscribes_only_during_its_execution(node):
    action = ArmStateGate(node, arm_side='right', right_target_joints='arm_r_joint1',
                          right_target_positions='0')
    assert action.joint_state_sub is None
    assert action.tick() == NodeStatus.RUNNING
    assert action.joint_state_sub is not None
    action._joint_state_callback(JointState(name=['arm_r_joint1'], position=[0.]))
    assert action.tick() == NodeStatus.SUCCESS
    assert action.joint_state_sub is None
    assert not hasattr(node, '_arm_state_gate_tf')
    action.reset()


def test_replay_missing_hand_ownership_fails_without_publishing_motion(node, monkeypatch):
    values = [0.] * len(replay.JOINTS)
    encoded = base64.b64encode(json.dumps({'v': 1, 'robot_type': 'ffw_sh5_rev1',
                              'samples': [[0., *values], [.2, *values]]}).encode()).decode()
    action = replay.ArmTrajectoryReplay(node, recording=encoded, topic_config=config())
    assert not action.joint_state_subscriptions and not action._pause_clients
    clock = SimpleNamespace(value=100.)
    monkeypatch.setattr(replay, 'time', SimpleNamespace(monotonic=lambda: clock.value))
    action._joint_states['/test/feedback'] = JointState(name=list(replay.JOINTS), position=values)
    action._joint_received = dict.fromkeys(replay.JOINTS, clock.value)
    assert action.tick() == NodeStatus.RUNNING
    assert action._thread is None
    clock.value += 3.
    action._joint_received = dict.fromkeys(replay.JOINTS, clock.value)
    assert action.tick() == NodeStatus.FAILURE
    assert action._thread is None
    assert not action.joint_state_subscriptions and not action._pause_clients
    action.reset()


def test_pose_sequence_has_zero_endpoint_velocity_and_limits_duration():
    samples, velocities = replay.compile_pose_sequence([0.] * 14, [[.1] * 14, [.2] * 14], .25)
    assert samples[0][0] == 0 and samples[2][0] > samples[1][0]
    assert velocities[0] == velocities[-1] == [0.] * 14
    assert all(0 < velocity <= .25 for velocity in velocities[1])
    with pytest.raises(ValueError):
        replay.compile_pose_sequence([0.] * 14, [[100.] * 14], .05)


@pytest.mark.parametrize('invalid', [float('nan'), float('inf'), -1., 0.])
def test_joint_control_rejects_invalid_duration_before_ros_resources(node, invalid):
    with pytest.raises(ValueError):
        JointControl(node, groups='arm_left', positions=','.join(['0'] * 7),
                     duration=invalid, topic_config=config())


def test_replay_uses_hand_pause_then_releases_handles_after_success(node):
    from rclpy.executors import SingleThreadedExecutor
    from std_srvs.srv import SetBool
    from trajectory_msgs.msg import JointTrajectory
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    calls = []
    measured = dict.fromkeys(replay.JOINTS, 0.)
    commands = []

    def service(label):
        def respond(request, response):
            calls.append((label, request.data))
            response.success = True
            return response
        return respond

    for side in ('left', 'right'):
        for operation in ('pause', 'allow_resume'):
            node.create_service(SetBool, f'/leader/hand_control/{side}/{operation}',
                                service(f'{side}/{operation}'))

    def command(msg):
        commands.append(msg)
        measured.update(zip(msg.joint_names, msg.points[-1].positions))

    for group, _ in replay.GROUPS:
        node.create_subscription(JointTrajectory, f'/test/{group}/command', command, 1)
    feedback = node.create_publisher(JointState, '/test/feedback', 1)
    values = [0.] * len(replay.JOINTS)
    encoded = base64.b64encode(json.dumps({'v': 1, 'robot_type': 'ffw_sh5_rev1',
        'samples': [[0., *values], [.2, *([.1] * len(values))]]}).encode()).decode()
    action = replay.ArmTrajectoryReplay(node, recording=encoded, topic_config=config())
    try:
        deadline = time.monotonic() + 5.
        while time.monotonic() < deadline:
            feedback.publish(JointState(name=list(measured), position=list(measured.values())))
            executor.spin_once(timeout_sec=.01)
            status = action.tick()
            if status != NodeStatus.RUNNING:
                break
        assert status == NodeStatus.SUCCESS
        assert len(commands) == 4
        assert all(len(message.points) == 2 for message in commands)
        assert sorted(calls) == [(f'{side}/{operation}', True)
            for side in ('left', 'right') for operation in ('allow_resume', 'pause')]
        assert not action.joint_state_subscriptions and not action._pause_clients
        assert all(channel['pub'] is None for channel in action._channels)
    finally:
        action.reset()
        executor.remove_node(node)
        executor.shutdown()
