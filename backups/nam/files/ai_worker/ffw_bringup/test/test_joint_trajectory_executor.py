from types import SimpleNamespace

import pytest

from ffw_bringup import joint_trajectory_executor as executor


@pytest.mark.parametrize('accepted_at,now,expected', [
    (None, 100.0, False),
    (100.0, 104.9, False),
    (100.0, 105.0, True),
])
def test_loose_hand_check_waits_for_accepted_motion_duration(monkeypatch, accepted_at, now, expected):
    monkeypatch.setattr(executor.time, 'monotonic', lambda: now)
    node = SimpleNamespace(
        hand_motion=True, goal_accepted_at=accepted_at, duration=5.0,
        current_positions=[2.5] * 20, current_velocities=[4.0] * 20,
        position_tolerance=3.2, velocity_tolerance=10.0,
        get_step_target_positions=lambda: [0.0] * 20)
    assert executor.JointTrajectoryExecutor.check_step_completion(node) is expected


def test_arm_completion_keeps_existing_precision():
    node = SimpleNamespace(
        hand_motion=False, current_positions=[0.2], current_velocities=[0.0],
        position_tolerance=0.1, velocity_tolerance=0.01,
        get_step_target_positions=lambda: [0.0])
    assert not executor.JointTrajectoryExecutor.check_step_completion(node)


def test_nonfinite_hand_feedback_does_not_pass(monkeypatch):
    monkeypatch.setattr(executor.time, 'monotonic', lambda: 110.0)
    node = SimpleNamespace(
        hand_motion=True, goal_accepted_at=100.0, duration=5.0,
        current_positions=[float('nan')], current_velocities=[0.0],
        position_tolerance=3.2, velocity_tolerance=10.0,
        get_step_target_positions=lambda: [0.0])
    assert not executor.JointTrajectoryExecutor.check_step_completion(node)
