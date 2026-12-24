"""Exercise the production observer with fake feedback; never start ROS or a robot."""
import importlib.util
import json
from pathlib import Path
import sys
from types import ModuleType, SimpleNamespace

import pytest

from orchestrator.bt.bt_core import NodeStatus
from orchestrator.bt.execution import tree_pause as pause_control


SOURCE = Path(__file__).resolve().parents[2] / 'orchestrator/bt/actions/arm_state_gate.py'


@pytest.fixture
def runtime(monkeypatch):
    qos = ModuleType('rclpy.qos')
    qos.QoSProfile = lambda **kwargs: kwargs
    qos.ReliabilityPolicy = SimpleNamespace(RELIABLE='reliable', BEST_EFFORT='best_effort')
    string_msg = ModuleType('std_msgs.msg')
    string_msg.String = object
    monkeypatch.setitem(sys.modules, 'std_msgs.msg', string_msg)
    sensor = ModuleType('sensor_msgs.msg')
    sensor.JointState = object
    monkeypatch.setitem(sys.modules, 'rclpy.qos', qos)
    monkeypatch.setitem(sys.modules, 'sensor_msgs.msg', sensor)
    spec = importlib.util.spec_from_file_location('_gate_completion_test', SOURCE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    clock = SimpleNamespace(value=100.0)
    timer = SimpleNamespace(monotonic=lambda: clock.value, time=lambda: 1000 + clock.value)
    module.time = timer
    monkeypatch.setattr(pause_control, 'time', timer)
    logs = []
    node = SimpleNamespace(
        create_subscription=lambda *args: object(),
        destroy_subscription=lambda sub: None,
        get_clock=lambda: SimpleNamespace(now=lambda: SimpleNamespace(nanoseconds=int((1000 + clock.value) * 1e9))),
        get_logger=lambda: SimpleNamespace(**{level: lambda msg, level=level: logs.append((level, msg))
                                            for level in ('info', 'warn', 'error')}),
    )

    def create(**overrides):
        args = dict(node=node, condition_mode='height_and_hand', arm_side='right',
                    height_min_m=1.0, work_height_max_m=0.7,
                    right_hand_joints='finger_r_joint6, finger_r_joint7',
                    right_hand_min_positions='0.5, 0.5', right_hand_max_positions='2, 2',
                    hold_sec=0.5, timeout_sec=5)
        args.update(overrides)
        action = module.ArmStateGate(**args)
        heights = {'right': 1.1, 'left': 1.1}
        action._hand_height = lambda side: heights[side]
        return action, heights

    def sample(action, values=(1.0, 1.0), names=('finger_r_joint6', 'finger_r_joint7'), age=0):
        stamp = 1000 + clock.value - age
        action._joint_state_callback(SimpleNamespace(name=list(names), position=list(values),
            header=SimpleNamespace(stamp=SimpleNamespace(sec=int(stamp), nanosec=int((stamp % 1) * 1e9)))))

    return SimpleNamespace(module=module, clock=clock, node=node, logs=logs, create=create, sample=sample)


def test_starting_high_and_closed_cannot_complete_until_work_visit(runtime):
    r = runtime
    action, heights = r.create()
    assert action.tick() == NodeStatus.RUNNING
    for _ in range(3):
        r.clock.value += 0.3
        r.sample(action)
        assert action.tick() == NodeStatus.RUNNING
    heights['right'] = 0.6
    action.tick()
    heights['right'] = 1.05
    r.sample(action)
    assert action.tick() == NodeStatus.RUNNING
    for _ in range(2):
        r.clock.value += 0.3
        r.sample(action)
        result = action.tick()
    assert result == NodeStatus.SUCCESS
    assert any('work visit observed' in msg for _, msg in r.logs)


def test_right_only_merges_partial_hand_feedback_without_left_or_gripper(runtime):
    r = runtime
    action, _ = r.create(require_work_visit=False, hold_sec=0)
    action.tick()
    r.sample(action, values=(1,), names=('finger_r_joint6',))
    assert action.tick() == NodeStatus.RUNNING
    r.sample(action, values=(1,), names=('finger_r_joint7',))
    assert action.tick() == NodeStatus.SUCCESS


def test_hold_restarts_if_height_or_hand_condition_breaks(runtime):
    r = runtime
    action, heights = r.create(require_work_visit=False)
    action.tick()
    r.sample(action)
    action.tick()
    r.clock.value += 0.4
    heights['right'] = 0.9
    assert action.tick() == NodeStatus.RUNNING
    heights['right'] = 1.1
    r.sample(action)
    action.tick()
    r.clock.value += 0.3
    r.sample(action, values=(0, 1))
    assert action.tick() == NodeStatus.RUNNING
    r.sample(action)
    action.tick()
    r.clock.value += 0.4
    r.sample(action)
    assert action.tick() == NodeStatus.RUNNING
    r.clock.value += 0.2
    r.sample(action)
    assert action.tick() == NodeStatus.SUCCESS


def test_stale_receipt_and_old_header_cannot_finish_and_timeout_has_reason(runtime):
    r = runtime
    action, _ = r.create(require_work_visit=False, timeout_sec=1.5, feedback_timeout_sec=0.3)
    action.tick()
    r.sample(action)
    action.tick()
    r.clock.value += 0.6
    assert action.tick() == NodeStatus.RUNNING
    assert action._condition_since is None
    r.sample(action, age=10)
    assert action.tick() == NodeStatus.RUNNING
    r.clock.value += 1
    assert action.tick() == NodeStatus.FAILURE
    assert 'fresh right hand joint' in r.logs[-1][1]


def test_samples_from_before_gate_start_cannot_finish(runtime):
    r = runtime
    action, _ = r.create(require_work_visit=False, hold_sec=0)
    r.sample(action)
    r.clock.value += 0.1
    action.tick()
    assert action.tick() == NodeStatus.RUNNING
    r.sample(action)
    assert action.tick() == NodeStatus.SUCCESS


def test_one_frozen_sample_cannot_satisfy_a_continuous_hold(runtime):
    r = runtime
    action, _ = r.create(require_work_visit=False)
    action.tick()
    r.sample(action)
    action.tick()
    r.clock.value += 0.6
    assert action.tick() == NodeStatus.RUNNING
    r.sample(action)
    assert action.tick() == NodeStatus.SUCCESS


def test_invalid_latest_joint_sample_cannot_reuse_an_older_valid_value(runtime):
    r = runtime
    action, _ = r.create(require_work_visit=False, hold_sec=0)
    action.tick()
    r.sample(action)
    r.sample(action, values=(float('nan'), 1))
    assert action.tick() == NodeStatus.RUNNING


def test_missing_tf_resets_hold_and_reports_its_frame_error(runtime):
    r = runtime
    action, _ = r.create(require_work_visit=False, timeout_sec=1)
    action.tick()
    r.sample(action)
    action.tick()
    def unavailable(side):
        raise ValueError('frame end_effector_r_link unavailable')
    action._hand_height = unavailable
    assert action.tick() == NodeStatus.RUNNING
    assert action._condition_since is None
    r.clock.value += 1.1
    assert action.tick() == NodeStatus.FAILURE
    assert 'end_effector_r_link unavailable' in r.logs[-1][1]


def test_both_sides_require_both_visits_and_both_hand_ranges(runtime):
    r = runtime
    action, heights = r.create(arm_side='both', hold_sec=0,
        left_hand_joints='finger_l_joint6', left_hand_min_positions='0.5', left_hand_max_positions='2')
    action.tick()
    heights['right'] = 0.6
    action.tick()
    heights.update(right=1.1, left=0.6)
    action.tick()
    heights['left'] = 1.1
    r.sample(action)
    assert action.tick() == NodeStatus.RUNNING
    r.sample(action, values=(1,), names=('finger_l_joint6',))
    assert action.tick() == NodeStatus.SUCCESS


def test_pause_resets_hold_and_reset_requires_another_work_visit(runtime):
    r = runtime
    action, heights = r.create()
    action.tick()
    heights['right'] = 0.6
    action.tick()
    heights['right'] = 1.1
    r.sample(action)
    action.tick()
    action.pause()
    r.clock.value += 10
    action.resume()
    r.sample(action)
    assert action.tick() == NodeStatus.RUNNING
    r.clock.value += 0.6
    r.sample(action)
    assert action.tick() == NodeStatus.SUCCESS
    action.reset()
    action.tick()
    r.sample(action)
    assert action.tick() == NodeStatus.RUNNING
    assert not action._work_seen


@pytest.mark.parametrize('change', [
    {'arm_side': 'invalid'}, {'condition_mode': 'invalid'},
    {'work_height_max_m': 1.0}, {'height_min_m': float('nan')},
    {'hold_sec': -1}, {'feedback_timeout_sec': 0}, {'timeout_sec': float('nan')},
    {'start_delay_sec': -1}, {'start_delay_sec': 5}, {'hand_threshold': -1},
    {'right_hand_joints': ''}, {'right_hand_min_positions': '2, 1', 'right_hand_max_positions': '1, 2'},
    {'right_hand_min_positions': 'nan, 1'}, {'right_hand_max_positions': '2'},
    {'right_hand_frame': 'base_link'},
])
def test_invalid_completion_configuration_is_rejected(runtime, change):
    with pytest.raises(ValueError):
        runtime.create(**change)


def test_legacy_joint_pose_and_close_then_open_remain_compatible(runtime):
    r = runtime
    action, _ = r.create(condition_mode='joint_pose', arm_side='both', hold_sec=0,
        left_target_joints='arm_l_joint1', left_target_positions='0.2',
        right_target_joints='arm_r_joint1', right_target_positions='0.3',
        detect_right_gripper=True)
    action.tick()
    names = ('arm_l_joint1', 'arm_r_joint1', 'gripper_r_joint1')
    r.sample(action, (.2, .3, 1), names)
    assert action.tick() == NodeStatus.RUNNING
    r.sample(action, (.2, .3, 0), names)
    assert action.tick() == NodeStatus.SUCCESS


def test_joint_pose_can_observe_just_one_arm(runtime):
    r = runtime
    action, _ = r.create(condition_mode='joint_pose', hold_sec=0,
                         right_target_joints='arm_r_joint4', right_target_positions='-2.5')
    action.tick()
    r.sample(action, (-2.5,), ('arm_r_joint4',))
    assert action.tick() == NodeStatus.SUCCESS


def test_sh5_resolves_real_hand_frames_and_preserves_custom_frames(runtime):
    r = runtime
    r.node.robot_type = 'ffw_sh5_rev1'
    action, _ = r.create()
    assert action.hand_frames == {'left': 'hx5_d20_left_base', 'right': 'hx5_d20_right_base'}
    custom, _ = r.create(right_hand_frame='custom_right_palm')
    assert custom.hand_frames['right'] == 'custom_right_palm'


def test_captured_grasp_passes_only_after_work_visit_and_rejects_open_fingers(runtime):
    r = runtime
    action, heights = r.create(height_min_m=1.347, work_height_max_m=1.247,
        right_hand_joints='finger_r_joint6, finger_r_joint10, finger_r_joint14, finger_r_joint18',
        right_hand_min_positions='.363592, .507787, .527728, .463301',
        right_hand_max_positions='.863592, 1.007787, 1.027728, .963301')
    names = ('finger_r_joint6', 'finger_r_joint10', 'finger_r_joint14', 'finger_r_joint18')
    grasp = (.613592, .757787, .777728, .713301)
    action.tick()
    heights['right'] = 1.347472
    r.sample(action, grasp, names)
    assert action.tick() == NodeStatus.RUNNING
    heights['right'] = 1.20
    action.tick()
    heights['right'] = 1.347472
    r.sample(action, (.1, .1, .1, .1), names)
    assert action.tick() == NodeStatus.RUNNING
    r.sample(action, grasp, names)
    action.tick()
    r.clock.value += .6
    r.sample(action, grasp, names)
    assert action.tick() == NodeStatus.SUCCESS


def test_hand_targets_with_tolerance_work_without_arm_targets(runtime):
    r = runtime
    action, _ = r.create(condition_mode='joint_pose', hold_sec=0,
        right_hand_target_positions='.6, .8', hand_threshold=.1)
    action.tick()
    r.sample(action, (.4, .8))
    assert action.tick() == NodeStatus.RUNNING
    r.sample(action, (.65, .85))
    assert action.tick() == NodeStatus.SUCCESS


def test_arm_and_hand_targets_are_both_required_with_independent_tolerances(runtime):
    r = runtime
    action, _ = r.create(condition_mode='joint_pose', hold_sec=0,
        right_target_joints='arm_r_joint4', right_target_positions='-2.5', joint_threshold=.05,
        right_hand_target_positions='.6, .8', hand_threshold=.25)
    action.tick()
    r.sample(action, (-2.3,), ('arm_r_joint4',))
    r.sample(action, (.7, .9))
    assert action.tick() == NodeStatus.RUNNING
    r.sample(action, (-2.48,), ('arm_r_joint4',))
    assert action.tick() == NodeStatus.SUCCESS


def test_start_delay_excludes_early_success_and_hold_starts_after_delay(runtime):
    r = runtime
    action, _ = r.create(condition_mode='joint_pose', start_delay_sec=2,
        right_hand_target_positions='.6, .8')
    action.tick()
    r.sample(action, (.6, .8))
    action.tick()
    r.clock.value += 1.9
    r.sample(action, (.6, .8))
    assert action.tick() == NodeStatus.RUNNING
    assert action._condition_since is None
    r.clock.value += .2
    action.tick()
    r.clock.value += .6
    r.sample(action, (.6, .8))
    assert action.tick() == NodeStatus.SUCCESS


def test_work_visit_is_observed_during_completion_start_delay(runtime):
    r = runtime
    action, heights = r.create(start_delay_sec=2)
    action.tick()
    heights['right'] = .6
    action.tick()
    heights['right'] = 1.1
    r.clock.value += 2.1
    r.sample(action)
    action.tick()
    r.clock.value += .6
    r.sample(action)
    assert action.tick() == NodeStatus.SUCCESS


def test_real_tf_lookup_is_nonblocking_shared_and_rejects_stale_transform(runtime, monkeypatch):
    r = runtime
    tf = ModuleType('tf2_ros')
    calls = []
    transform = SimpleNamespace(header=SimpleNamespace(stamp=SimpleNamespace(sec=1100, nanosec=0)),
        transform=SimpleNamespace(translation=SimpleNamespace(z=1.1)))

    class Buffer:
        def __init__(self, **kwargs):
            calls.append(('buffer', kwargs))

        def lookup_transform(self, *args):
            calls.append(('lookup', args))
            return transform

    tf.Buffer = Buffer
    tf.TransformListener = lambda *args, **kwargs: calls.append(('listener', kwargs))
    monkeypatch.setitem(sys.modules, 'tf2_ros', tf)
    for name, cls in [('rclpy.time', 'Time'), ('rclpy.duration', 'Duration')]:
        module = ModuleType(name)
        setattr(module, cls, lambda **kwargs: object())
        monkeypatch.setitem(sys.modules, name, module)
    action, _ = r.create(require_work_visit=False, hold_sec=0)
    del action._hand_height
    action.tick()
    assert action._hand_height('right') == 1.1
    assert calls[-1][1][:2] == ('base_link', 'end_effector_r_link')
    assert len(calls[-1][1]) == 3  # no blocking lookup timeout
    another, _ = r.create(require_work_visit=False)
    del another._hand_height
    another.tick()
    another._hand_height('right')
    assert sum(name == 'listener' for name, _ in calls) == 1
    r.clock.value += 2
    with pytest.raises(ValueError, match='stale TF'):
        action._hand_height('right')


@pytest.mark.parametrize('mode', ['hand_mount_distance', 'thumb_motor_distance'])
@pytest.mark.parametrize('rule,distance,passes', [
    ('within_tolerance', .29, True), ('within_tolerance', .35, False),
    ('at_most', .29, True), ('at_most', .31, False),
    ('at_least', .31, True), ('at_least', .29, False),
])
def test_distance_modes_observe_both_frames_without_joint_or_work_visit(runtime, monkeypatch, mode, rule, distance, passes):
    r = runtime
    r.node.robot_type = 'ffw_sh5_rev1'
    calls = []
    def measure(node, left, right, *args):
        calls.append((left, right))
        return distance, 1000 + r.clock.value
    monkeypatch.setattr(r.module, 'measure_gate_distance', measure)
    action, _ = r.create(condition_mode=mode, hold_sec=0, distance_target_m=.3,
        distance_tolerance_m=.02, distance_rule=rule, right_hand_joints='',
        right_hand_target_positions='unused invalid legacy targets')
    assert action.joint_state_sub is None
    action.tick()
    assert action.tick() == (NodeStatus.SUCCESS if passes else NodeStatus.RUNNING)
    assert calls[-1] == (('hx5_d20_left_base', 'hx5_d20_right_base') if mode == 'hand_mount_distance'
                          else ('finger_l_link4', 'finger_r_link4'))


def test_distance_delay_hold_reset_and_frozen_tf(runtime, monkeypatch):
    r = runtime
    feedback = {'distance': .3, 'stamp': 1100.0}
    monkeypatch.setattr(r.module, 'measure_gate_distance', lambda *args: (feedback['distance'], feedback['stamp']))
    action, _ = r.create(condition_mode='thumb_motor_distance', start_delay_sec=1,
        distance_target_m=.3, distance_tolerance_m=.02)
    action.tick()
    assert action.tick() == NodeStatus.RUNNING
    assert action._condition_since is None
    r.clock.value += 1.1
    action.tick()
    r.clock.value += .6
    assert action.tick() == NodeStatus.RUNNING  # a single frozen transform cannot fill the hold
    feedback['stamp'] += 1.7
    assert action.tick() == NodeStatus.SUCCESS
    action.reset()
    assert action._distance_hold_stamp is None
    action.tick()
    feedback['distance'] = .5
    assert action.tick() == NodeStatus.RUNNING
    assert action._condition_since is None


def test_missing_distance_tf_resets_hold_and_timeout_names_the_problem(runtime, monkeypatch):
    r = runtime
    def missing(*args): raise ValueError('finger_l_link4 missing')
    monkeypatch.setattr(r.module, 'measure_gate_distance', missing)
    action, _ = r.create(condition_mode='thumb_motor_distance', timeout_sec=1)
    action.tick()
    assert action.tick() == NodeStatus.RUNNING
    r.clock.value += 1.1
    assert action.tick() == NodeStatus.FAILURE
    assert 'finger_l_link4 missing' in r.logs[-1][1]


@pytest.mark.parametrize('params', [
    {'distance_target_m': -1}, {'distance_target_m': float('nan')},
    {'distance_tolerance_m': -1}, {'distance_tolerance_m': float('inf')},
    {'distance_rule': 'invalid'}, {'left_thumb_frame': ''},
    {'right_thumb_frame': 'finger_l_link4'}, {'feedback_timeout_sec': 0},
])
def test_invalid_distance_config_is_rejected(runtime, params):
    with pytest.raises(ValueError):
        runtime.create(condition_mode='thumb_motor_distance', **params)


def test_distance_uses_3d_translation_and_rejects_nonfinite_feedback(runtime, monkeypatch):
    r = runtime
    transform = SimpleNamespace(transform=SimpleNamespace(translation=SimpleNamespace(x=.03, y=.04, z=.12)))
    monkeypatch.setattr(r.module, 'gate_transform', lambda *args: (transform, 1100))
    assert r.module.measure_gate_distance(r.node, 'left', 'right')[0] == pytest.approx(.13)
    transform.transform.translation.z = float('nan')
    with pytest.raises(ValueError, match='Non-finite'):
        r.module.measure_gate_distance(r.node, 'left', 'right')
    with pytest.raises(ValueError, match='different'):
        r.module.measure_gate_distance(r.node, 'left', 'left')


def test_distance_capture_reports_available_pair_when_other_pair_is_missing(runtime, monkeypatch):
    r = runtime
    r.node.robot_type = 'ffw_sh5_rev1'
    def measure(node, left, right):
        if left == 'finger_l_link4': raise ValueError('thumb TF missing')
        return .42, 1100
    monkeypatch.setattr(r.module, 'measure_gate_distance', measure)
    readings = r.module.gate_distance_snapshot(r.node)['readings']
    assert readings['hand_mount_distance']['distance_m'] == .42
    assert readings['thumb_motor_distance']['error'] == 'thumb TF missing'


def test_height_only_ignores_hand_targets_and_work_visit_without_joint_states(runtime):
    r = runtime
    action, heights = r.create(condition_mode='height_only', hold_sec=0,
        require_work_visit=True, work_height_max_m=2,
        right_hand_joints='', right_hand_target_positions='invalid unused hand target')
    assert action.joint_state_sub is None
    assert not action.require_work_visit
    assert not action.hand_ranges
    action.tick()
    heights['right'] = .9
    assert action.tick() == NodeStatus.RUNNING
    heights['right'] = 1.0
    assert action.tick() == NodeStatus.SUCCESS
    assert 'Height reached' in r.logs[-1][1]


def test_height_only_both_sides_must_reach_threshold(runtime):
    r = runtime
    action, heights = r.create(condition_mode='height_only', arm_side='both', hold_sec=0)
    action.tick()
    heights.update(left=.9, right=1.2)
    assert action.tick() == NodeStatus.RUNNING
    heights['left'] = 1.0
    assert action.tick() == NodeStatus.SUCCESS


def test_height_only_delay_hold_requires_updated_tf_and_restarts_on_height_drop(runtime):
    r = runtime
    action, heights = r.create(condition_mode='height_only', start_delay_sec=.5, hold_sec=.5)
    stamp = {'value': 1100}
    def height(side):
        action._height_stamps[side] = stamp['value']
        return heights[side]
    action._hand_height = height
    action.tick()
    assert action.tick() == NodeStatus.RUNNING
    r.clock.value += .6
    action.tick()
    r.clock.value += .6
    assert action.tick() == NodeStatus.RUNNING  # frozen TF cannot fill the hold
    heights['right'] = .8
    assert action.tick() == NodeStatus.RUNNING
    assert action._condition_since is None
    heights['right'] = 1.1
    stamp['value'] += 1.3
    action.tick()
    r.clock.value += .6
    stamp['value'] += .6
    assert action.tick() == NodeStatus.SUCCESS
    action.reset()
    assert not action._height_stamps
    assert not action._height_hold_stamps


def test_height_only_missing_tf_times_out_with_frame_reason(runtime):
    r = runtime
    action, _ = r.create(condition_mode='height_only', timeout_sec=1)
    def missing(side): raise ValueError('right mounting frame unavailable')
    action._hand_height = missing
    action.tick()
    assert action.tick() == NodeStatus.RUNNING
    r.clock.value += 1.1
    assert action.tick() == NodeStatus.FAILURE
    assert 'right mounting frame unavailable' in r.logs[-1][1]


@pytest.mark.parametrize('config', [{'height_min_m': float('nan')}, {'right_hand_frame': 'base_link'},
                                   {'height_reference_frame': ''}, {'feedback_timeout_sec': 0}])
def test_height_only_still_validates_height_and_tf_configuration(runtime, config):
    with pytest.raises(ValueError):
        runtime.create(condition_mode='height_only', **config)


def ttg(r, gate, frames, **overrides):
    sample = dict(available=True, frames=frames, timestamp=r.module.time.time(),
                  model_path='/model', instruction='pick')
    if type(frames) in (int, float):
        sample.update(seconds=frames / 15, dataset_fps=15)
    sample.update(overrides)
    gate._ttg_callback(SimpleNamespace(data=json.dumps(sample)))


def test_ttg_uses_only_predictions_and_closes_subscription_on_success_and_reset(runtime):
    r = runtime
    subs, closed = [], []
    r.node.create_subscription = lambda *args: subs.append(args) or args
    r.node.destroy_subscription = closed.append
    gate, _ = r.create(condition_mode='ttg', ttg_threshold_sec='0.5', hold_sec=0,
                       right_hand_target_positions='bad', right_target_positions='bad')
    assert gate.tick() == NodeStatus.RUNNING
    assert [sub[1] for sub in subs] == ['/groot/ttg']
    ttg(r, gate, 7.6)
    assert gate.tick() == NodeStatus.RUNNING
    r.clock.value += .1
    ttg(r, gate, 7.5)
    assert gate.tick() == gate.tick() == NodeStatus.SUCCESS
    assert closed == subs
    gate.reset()
    assert gate.tick() == gate.tick() == NodeStatus.RUNNING
    assert len(subs) == 2
    gate.reset()
    assert closed == subs


def test_ttg_seconds_follows_published_rate_and_accepts_equality(runtime):
    r = runtime
    gate, _ = r.create(condition_mode='ttg', ttg_threshold_sec=.5, hold_sec=0)
    gate.tick()
    ttg(r, gate, 10)
    assert gate.tick() == NodeStatus.RUNNING
    assert '0.6667 s' in gate._last_condition
    r.clock.value += .1
    ttg(r, gate, 10, seconds=.5, dataset_fps=20)
    assert gate.tick() == NodeStatus.SUCCESS
    assert '≤ 0.5 s' in gate._last_condition


def test_ttg_legacy_frames_retains_original_boundary(runtime):
    r = runtime
    gate, _ = r.create(condition_mode='ttg', ttg_threshold_frames='7', hold_sec=0)
    gate.tick()
    ttg(r, gate, 7.01)
    assert gate.tick() == NodeStatus.RUNNING
    r.clock.value += .1
    ttg(r, gate, 7)
    assert gate.tick() == NodeStatus.SUCCESS


def test_ttg_hold_requires_new_predictions_and_records_excursions_between_ticks(runtime):
    r = runtime
    gate, _ = r.create(condition_mode='ttg', hold_sec=.5, feedback_timeout_sec=1)
    gate.tick()
    ttg(r, gate, 12)
    stamp = r.module.time.time()
    r.clock.value += .6
    ttg(r, gate, 12, timestamp=stamp)
    assert gate.tick() == NodeStatus.RUNNING
    ttg(r, gate, 20)
    r.clock.value += .1
    ttg(r, gate, 0)
    assert gate.tick() == NodeStatus.RUNNING
    r.clock.value += .5
    ttg(r, gate, 15)
    assert gate.tick() == NodeStatus.SUCCESS


@pytest.mark.parametrize('invalid', [
    {'seconds': -1}, {'seconds': True}, {'seconds': None}, {'seconds': '0.5'},
    {'seconds': float('inf')}, {'seconds': float('nan')},
    {'frames': -1}, {'frames': True}, {'frames': float('nan')}, {'frames': float('inf')},
    {'frames': '1'}, {'timestamp': 1099.99}, {'timestamp': 1101}, {'timestamp': None},
    {'available': False}, {'available': 'true'}, {'instruction': []},
])
def test_ttg_never_accepts_invalid_unavailable_pre_entry_or_future_samples(runtime, invalid):
    r = runtime
    gate, _ = r.create(condition_mode='ttg', hold_sec=0)
    gate.tick()
    ttg(r, gate, **{'frames': 1, **invalid})
    assert gate.tick() == NodeStatus.RUNNING
    for data in ['invalid', '[]', '{}', '{"available":false}',
                 '{"available":true,"frames":0,"timestamp":1100}']:
        gate._ttg_callback(SimpleNamespace(data=data))
        assert gate.tick() == NodeStatus.RUNNING


def test_ttg_delay_pause_stale_gap_and_missing_feedback_timeout(runtime):
    r = runtime
    gate, _ = r.create(condition_mode='ttg', start_delay_sec=.5, feedback_timeout_sec=.75,
                       hold_sec=.5, timeout_sec=3)
    gate.tick()
    ttg(r, gate, 2)
    r.clock.value += .5
    ttg(r, gate, 2)
    assert gate.tick() == NodeStatus.RUNNING
    gate.pause()
    r.clock.value += 5
    ttg(r, gate, 1)
    gate.resume()
    ttg(r, gate, 1, timestamp=r.module.time.time() - .1)
    assert gate.tick() == NodeStatus.RUNNING
    assert gate._ttg_sample is None
    ttg(r, gate, 1)
    r.clock.value += 1
    ttg(r, gate, 1)
    assert gate.tick() == NodeStatus.RUNNING
    r.clock.value += 1
    assert gate.tick() == NodeStatus.RUNNING
    assert gate._condition_since is None
    r.clock.value += .5
    assert gate.tick() == NodeStatus.FAILURE
    assert gate._ttg_sub is None
    assert '/groot/ttg' in r.logs[-1][1]


def test_ttg_checks_supervised_model_and_instruction_and_resets_on_unavailable(runtime):
    r = runtime
    r.node.inference_supervisor = SimpleNamespace(backend='groot', running=True,
                                                 model_path='/model', instruction='pick')
    gate, _ = r.create(condition_mode='ttg')
    gate.tick()
    for override in [{'model_path': '/old'}, {'instruction': 'place'}, {'available': False}]:
        r.clock.value += .1
        ttg(r, gate, 2)
        r.clock.value += .6
        ttg(r, gate, 2, **override)
        assert gate.tick() == NodeStatus.RUNNING
        assert gate._condition_since is None
    r.clock.value += .1
    ttg(r, gate, 2)
    r.clock.value += .6
    ttg(r, gate, 2)
    assert gate.tick() == NodeStatus.SUCCESS


@pytest.mark.parametrize('config', [
    {'ttg_threshold_sec': -1}, {'ttg_threshold_sec': 'nan'}, {'ttg_threshold_sec': 'inf'},
    {'ttg_threshold_sec': ''}, {'ttg_threshold_sec': True},
    {'ttg_threshold_frames': -1}, {'ttg_threshold_frames': 'nan'},
    {'feedback_timeout_sec': 0}, {'feedback_timeout_sec': 'inf'}, {'timeout_sec': -1},
])
def test_ttg_rejects_invalid_configuration(runtime, config):
    with pytest.raises(ValueError):
        runtime.create(condition_mode='ttg', **config)


def test_ttg_unavailable_invalidates_pending_success_even_on_replay(runtime):
    r = runtime
    gate, _ = r.create(condition_mode='ttg', hold_sec=0)
    gate.tick()
    stamp = r.module.time.time()
    ttg(r, gate, 0)
    gate._ttg_callback(SimpleNamespace(data='{"available":false}'))
    r.clock.value += .1
    ttg(r, gate, 0, timestamp=stamp)
    assert gate.tick() == NodeStatus.RUNNING
    ttg(r, gate, 0)
    assert gate.tick() == NodeStatus.SUCCESS
