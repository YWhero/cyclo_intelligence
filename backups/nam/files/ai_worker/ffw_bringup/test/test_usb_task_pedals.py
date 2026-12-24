import yaml
import json
import importlib.util
from concurrent.futures import Future
from pathlib import Path
from types import SimpleNamespace, MethodType

import pytest

spec = importlib.util.spec_from_file_location('pedals', Path(__file__).resolve().parents[1] / 'ffw_bringup/usb_task_pedals.py')
pedals = importlib.util.module_from_spec(spec)
spec.loader.exec_module(pedals)


def completed():
    future = Future()
    future.set_result(SimpleNamespace(success=True))
    return future


@pytest.fixture
def robot(monkeypatch):
    monkeypatch.setattr(pedals.time, 'monotonic', lambda: 100.)
    requests, controls, arm, hand = [], [], [], []
    def call(request):
        requests.append(request.data)
        return completed()
    status = SimpleNamespace(active_control_mode=1, requested_arms='right',
                             left_preset_id=1, right_preset_id=2)
    grasp = Future()
    grasp.set_result(SimpleNamespace(success=True, message=json.dumps({'right': {
        'joint_names': ['finger2'], 'positions': [-1.2], 'release_positions': [0.3]}})))
    node = SimpleNamespace(
        offsets=None, stop_requested_at=None,
        grasp_client=SimpleNamespace(service_is_ready=lambda: True, call_async=lambda request: grasp),
        source='teleop', source_at=100., status=status, pending_pose=None,
        joints={'finger1': 0.7, 'finger2': -0.4}, joints_at=100., hand_tolerance=2.0,
        record_snapshot=(0,100.), trigger=SimpleNamespace(publish=lambda msg: controls.append(msg)),
        record_hands=[('hand' if side == 'l' else 'hand2',
                     [f'finger_{side}_joint{i}' for i in range(1, 21)],
                     pedals.record_hand_positions('left' if side == 'l' else 'right',
                         {'joint_names': list(range(20))},
                         yaml.safe_load((Path(__file__).resolve().parents[1] / 'config/common/hand_presets.yaml').read_text())))
                    for side in ('l', 'r')],
        stop_hand=('hand2', [f'finger_r_joint{i}' for i in range(1, 21)],
                   pedals.record_hand_positions('right', {'joint_names': list(range(20))},
                       yaml.safe_load((Path(__file__).resolve().parents[1] / 'config/common/hand_presets.yaml').read_text()), '3finger')),
        source_client=SimpleNamespace(service_is_ready=lambda: True, call_async=call),
        control_publisher=SimpleNamespace(publish=controls.append),
        targets={'right': [('arm', ['arm1'], [0.2])], 'left': [('arm_left', ['arm2'], [-0.3])]},
        trajectory_publishers={'arm_left': SimpleNamespace(publish=arm.append), 'arm': SimpleNamespace(publish=arm.append),
                               'hand': SimpleNamespace(publish=hand.append),
                               '/leader/joint_trajectory_command_broadcaster_right_hand/joint_trajectory': SimpleNamespace(publish=hand.append),
                               'hand2': SimpleNamespace(publish=hand.append)},
        get_logger=lambda: SimpleNamespace(info=lambda x: None, warning=lambda x: None,
                                          error=lambda x: None))
    for method in ('pose', 'update_pose', 'finish_pose', 'record_event', 'check_record_stop'):
        setattr(node, method, MethodType(getattr(pedals.TaskPedals, method), node))
    return node, requests, controls, arm, hand


def test_arm_pose_grasps_current_preset_then_restores_teleop_with_arms_paused(robot):
    node, requests, controls, arm, hand = robot
    node.joints.clear()
    node.pose('right')
    assert requests == [False]
    assert not arm and not hand
    node.source = 'model_action'
    node.update_pose(100.2)
    assert len(arm) == 1 and len(hand) == 1
    assert list(hand[0].points[0].positions) == pytest.approx([-1.2])
    node.update_pose(103.5)
    assert requests == [False, True]
    node.source = 'teleop'
    node.update_pose(103.6)
    assert controls[-1].enabled_arms == 'none'
    assert node.pending_pose is None


def test_model_source_pose_and_busy_press(robot):
    node, requests, controls, arm, hand = robot
    node.source = 'model_action'
    node.pose('right')
    node.pose('right')
    assert len(arm) == 1
    node.update_pose(104)
    assert requests == [True]
    node.source = 'teleop'
    node.update_pose(104.1)
    assert node.pending_pose is None
    assert controls[-1].enabled_arms == 'none'


def test_left_pedal_uses_current_preset_release_positions(robot):
    node, requests, controls, arm, hand = robot
    future = Future()
    future.set_result(SimpleNamespace(success=True, message=json.dumps({'left': {
        'joint_names': ['finger1'], 'positions': [-1.2], 'release_positions': [0.3]}})))
    node.grasp_client.call_async = lambda _: future
    topic = '/leader/joint_trajectory_command_broadcaster_left_hand/joint_trajectory'
    node.trajectory_publishers[topic] = SimpleNamespace(publish=hand.append)
    node.source = 'model_action'
    node.pose('left')
    assert list(arm[0].points[0].positions) == [-0.3]
    assert list(hand[0].points[0].positions) == [0.3]


def test_source_change_interrupts_pose_without_overriding_user(robot):
    node, requests, controls, arm, hand = robot
    node.source = 'model_action'
    node.pose('right')
    node.source = 'teleop'
    node.update_pose(100.1)
    assert node.pending_pose is None
    assert not requests and not controls


def test_arm_handoff_timeout_does_not_restart_teleop(robot):
    node, requests, controls, arm, hand = robot
    node.source_client.call_async = lambda request: Future()
    node.pose('right')
    node.update_pose(106)
    assert not arm


@pytest.mark.parametrize('duration,expected', [(0.1,None),(.2,'right'),(1.9,'right'),(2.,'left')])
def test_center_press_duration(duration, expected):
    center = pedals.CenterPress()
    center.press(0)
    assert center.release(duration) == expected


def test_center_long_press_cancels_once():
    center = pedals.CenterPress()
    center.press(0)
    assert center.tick(2) == 'left'
    assert center.tick(3) is None
    assert center.release(4) is None


def test_record_start_uses_parallel_release_both_hands_before_trigger(robot):
    node, requests, controls, arm, hand = robot
    node.source = 'model_action'
    node.record_event('right')
    assert len(arm) == 2 and len(hand) == 2 and not controls
    assert [list(m.points[0].positions) for m in arm] == [[-0.3], [0.2]]
    for message, side in zip(hand, ('l', 'r')):
        assert list(message.joint_names) == [f'finger_{side}_joint{i}' for i in range(1, 21)]
        assert list(message.points[0].positions) == [0.0, 1.5 if side == 'l' else -1.5] + [0.0] * 18
    node.joints_at = 104.
    node.record_snapshot = (0,104.)
    node.update_pose(104.)
    assert [m.data for m in controls] == ['right']
    assert node.pending_pose['stage'] == 'starting_recording'
    node.record_snapshot = (1,104.1)
    node.update_pose(104.1)
    assert requests == [True]
    node.source = 'teleop'
    node.update_pose(104.2)
    assert node.pending_pose is None
    assert controls[-1].enabled_arms == 'right'
    assert controls[-1].control_mode == 1


@pytest.mark.parametrize(('event', 'confirmed_phase'), [('right', 2), ('left', 0)])
def test_record_end_moves_only_right_hand_after_confirmation(robot, event, confirmed_phase):
    node, requests, controls, arm, hand = robot
    node.record_snapshot = (1, 100.)
    node.record_event(event)
    node.check_record_stop(100.1)
    assert not arm and not hand and not requests
    # Stop pose must not depend on whichever preset is currently selected.
    node.grasp_client.service_is_ready = lambda: False
    node.record_snapshot = (confirmed_phase, 100.2)
    node.check_record_stop(100.2)
    assert controls[-1].enabled_arms == 'none'
    assert requests == [False]
    assert not hand and not arm
    node.source = 'model_action'
    node.update_pose(100.3)
    assert not arm and len(hand) == 1
    assert list(hand[0].points[0].positions) == [
        .199, -1.571, 0., 0., -.147, 0., 0., 0., .148, 0., 0., 0.,
        .148, 1.197, 1.501, 1.197, .148, 1.197, 1.501, 1.197]
    assert node.stop_requested_at is None
    node.check_record_stop(100.4)
    node.joints.clear()
    node.update_pose(104.)
    assert requests == [False, True]
    node.source = 'teleop'
    node.update_pose(104.1)
    assert node.pending_pose is None
    assert controls[-1].enabled_arms == 'none'
    assert len(hand) == 1 and not arm


def test_duplicate_start_during_opening_is_ignored(robot):
    node, requests, controls, arm, hand = robot
    node.source = 'model_action'
    node.record_event('right')
    node.record_event('right')
    assert len(hand) == 2 and not controls


def test_cancel_pending_start_does_not_later_start_recording(robot):
    node, requests, controls, arm, hand = robot
    node.source = 'model_action'
    node.record_event('right')
    node.record_event('left')
    node.update_pose(104.)
    assert [m.data for m in controls] == ['left']
    assert node.stop_requested_at is None
    assert node.pending_pose['stage'] == 'restoring'
    node.source = 'teleop'
    node.update_pose(104.1)
    assert controls[-1].enabled_arms == 'none'
    assert node.pending_pose is None


def test_record_start_needs_no_motor_feedback(robot):
    node, requests, controls, arm, hand = robot
    node.source = 'model_action'
    node.joints.clear()
    node.joints_at = 0.
    node.record_event('right')
    node.record_snapshot = (0,104.)
    node.update_pose(104.)
    assert controls[-1].data == 'right'


def test_missing_preset_service_does_not_move(robot):
    node, requests, controls, arm, hand = robot
    node.grasp_client.service_is_ready = lambda: False
    node.pose('right')
    assert not requests and not arm and not hand
    assert node.pending_pose is None


def test_record_status_change_cancels_delayed_start(robot):
    node, requests, controls, arm, hand = robot
    node.source = 'model_action'
    node.record_event('right')
    node.joints_at = 104.
    node.record_snapshot = (1,104.)
    node.update_pose(104.)
    assert not controls
    node.source = 'teleop'
    node.update_pose(104.1)
    assert controls[-1].enabled_arms == 'none'
    assert node.pending_pose is None


def test_record_start_still_restores_previous_teleop_after_confirmation(robot):
    node, requests, controls, arm, hand = robot
    node.record_event('right')
    node.source = 'model_action'
    node.update_pose(100.1)
    node.joints_at = 104.
    node.record_snapshot = (0,104.)
    node.update_pose(104.)
    assert requests == [False]
    node.record_snapshot = (1,104.1)
    node.update_pose(104.1)
    assert requests == [False,True]
    node.source = 'teleop'
    node.update_pose(104.2)
    assert node.pending_pose is None
    assert controls[-1].enabled_arms == 'right'


def test_record_confirmation_timeout_does_not_start_following(robot):
    node, requests, controls, arm, hand = robot
    node.source = 'model_action'
    node.record_event('right')
    node.record_snapshot = (0, 104.)
    node.update_pose(104.)
    node.update_pose(110.)
    assert node.pending_pose['stage'] == 'starting_recording'
    node.update_pose(285.)
    node.source = 'teleop'
    node.update_pose(285.1)
    assert controls[-1].enabled_arms == 'none'
    assert node.pending_pose is None


def test_record_following_waits_for_slow_control_source_restore(robot):
    node, requests, controls, arm, hand = robot
    node.source = 'model_action'
    node.record_event('right')
    node.record_snapshot = (0, 104.)
    node.update_pose(104.)
    restore = Future()
    node.source_client.call_async = lambda request: restore
    node.record_snapshot = (1, 104.1)
    node.update_pose(104.1)
    node.update_pose(124.1)
    assert node.pending_pose['stage'] == 'restoring'
    assert len(controls) == 1  # Only the recording trigger; no following yet.
    restore.set_result(SimpleNamespace(success=True))
    node.source = 'teleop'
    node.update_pose(124.2)
    assert controls[-1].enabled_arms == 'right'
    assert node.pending_pose is None


def test_record_following_restore_still_times_out(robot):
    node, requests, controls, arm, hand = robot
    node.source = 'model_action'
    node.record_event('right')
    node.record_snapshot = (0, 104.)
    node.update_pose(104.)
    node.source_client.call_async = lambda request: Future()
    node.record_snapshot = (1, 104.1)
    node.update_pose(104.1)
    node.update_pose(134.2)
    assert node.pending_pose is None
    assert len(controls) == 1  # Never enable following without source confirmation.


def test_base_settles_before_init_and_right_following(robot):
    node, requests, controls, arm, hand = robot
    node.source = 'model_action'
    arrivals = iter([False, True])
    node.offsets = SimpleNamespace(step=lambda now: next(arrivals), stop=lambda: None, index=0)
    node.record_event('right')
    assert not arm and not hand and not controls
    node.update_pose(100.5)
    assert len(arm) == 2 and len(hand) == 2 and not controls
    node.record_snapshot = (0, 104.)
    node.update_pose(104.)
    assert [m.data for m in controls] == ['right'] and node.offsets.index == 0
    node.update_pose(250.)
    assert node.pending_pose['stage'] == 'starting_recording'
    node.record_snapshot = (1, 251.)
    node.update_pose(251.)
    node.source = 'teleop'
    node.update_pose(251.1)
    assert controls[-1].enabled_arms == 'right' and node.offsets.index == 1


@pytest.mark.parametrize("displaced", [(1., 0., 0.), (0., 0., 0.5)])
def test_new_start_reanchors_offsets_after_out_of_range(displaced):
    from unittest.mock import Mock
    offsets = pedals.RecordingOffsets(Mock())
    offsets.origin = (0., 0., 0.)
    offsets.index = offsets.arrived_index = 5
    offsets.pose = displaced
    offsets.pose_at = offsets.head_at = 100.
    offsets.angles = (0.68, 0.01)
    with pytest.raises(ValueError, match='Press center again'):
        offsets.step(100.)
    assert offsets.base is None and offsets.origin is None
    assert offsets.index == 0 and offsets.arrived_index is None
    with pytest.raises(ValueError, match='Missing fresh'):
        offsets.step(101.)
    offsets.pose_at = offsets.head_at = 102.
    assert not offsets.step(102.)
    assert offsets.origin == displaced
    cmd = offsets.base.publish.call_args.args[0]
    assert cmd.linear.y == pytest.approx(-.02)
    assert cmd.angular.z == 0.
