import fcntl
import importlib.util
import json
import re
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import Mock

import pytest

ROOT = Path(__file__).parent


@pytest.fixture
def api(tmp_path, monkeypatch):
    spec = importlib.util.spec_from_file_location('cycle_home', ROOT / 'cycle_home.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setitem(sys.modules, 'cycle_home', module)
    for key in ('STATE', 'CANCEL', 'LOCK'):
        monkeypatch.setattr(module, key, tmp_path / key)
    return module


@pytest.fixture
def worker(api):
    spec = importlib.util.spec_from_file_location('cycle_home_worker', ROOT / 'cycle_home_worker.py')
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def test_unsupported_robot_never_starts_worker(api, monkeypatch):
    popen = Mock()
    monkeypatch.setattr(api.subprocess, 'Popen', popen)
    with pytest.raises(api.HTTPException) as exc:
        api.start(api.HomeRequest(robot_type='unknown'))
    assert exc.value.status_code == 400
    popen.assert_not_called()


def test_preparation_lock_blocks_home(api, monkeypatch):
    popen = Mock()
    monkeypatch.setattr(api.subprocess, 'Popen', popen)
    with api.LOCK.open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        with pytest.raises(api.HTTPException) as exc:
            api.start(api.HomeRequest(robot_type='ffw_sh5_rev1'))
    assert exc.value.status_code == 409
    popen.assert_not_called()


def test_home_opens_both_hands_with_ui_preset_and_preserves_other_task_targets(api):
    ui = (ROOT.parents[1] / 'orchestrator/ui/src/utils/inferencePoseControl.js').read_text()
    captured = re.search(r'const SH5_OPEN_RIGHT_HAND = (\[[\s\S]*?\]);', ui).group(1)
    right = json.loads(re.sub(r',\s*\]', ']', captured))
    assert len(right) == 20
    left = [-value if i in (0, 1, 2, 3, 4, 8, 12, 16) else value for i, value in enumerate(right)]
    recorded = json.loads((ROOT / 'vitacformer_start_profiles.json').read_text())
    for task_name, profile in api.TASK_PROFILES.items():
        hands = []
        originals = {group['action']: group for group in recorded[task_name]['groups']}
        assert '/head_controller/follow_joint_trajectory' in originals
        assert {group['action'] for group in profile['groups']} == (
            set(originals) - {'/head_controller/follow_joint_trajectory'}
        )
        assert not any(name.startswith('head_') for group in profile['groups'] for name in group['joint_names'])
        for group in profile['groups']:
            original = originals[group['action']]
            if group['action'].startswith('/hand_'):
                side = group['action'][6]
                hands.append(side)
                values = dict(zip((f'finger_{side}_joint{i + 1}' for i in range(20)), left if side == 'l' else right))
                assert group['target'] == [values[name] for name in group['joint_names']]
                assert 'measured' not in group  # Arrival must use the new, clamped target.
                assert group['tolerance'] == original['tolerance']
            else:
                assert group == original
        assert sorted(hands) == ['l', 'r']
        assert not any('swerve' in group['action'] for group in profile['groups'])
    assert api.PROFILES['ffw_sh5_rev1'] == api.TASK_PROFILES['Task905']


def test_failed_stop_never_moves(worker):
    home = worker.Home.__new__(worker.Home)
    home.stage = Mock()
    home.stop = Mock(side_effect=RuntimeError('hold failed'))
    home.preflight = Mock()
    home.move = Mock()
    with pytest.raises(RuntimeError, match='hold failed'):
        home.run()
    home.preflight.assert_not_called()
    home.move.assert_not_called()


def test_stop_acknowledgement_from_rho_is_required(worker, monkeypatch):
    command = type('Request', (), {'STOP': 4, 'STOP_INFERENCE': 10})
    interfaces = SimpleNamespace(SendCommand=SimpleNamespace(Request=command), InferenceCommand=SimpleNamespace(Request=command))
    monkeypatch.setitem(sys.modules, 'interfaces.srv', interfaces)
    home = worker.Home.__new__(worker.Home)
    home.robot_type = 'ffw_sh5_rev1'
    home.phase = SimpleNamespace(robot_type='ffw_sh5_rev1', inference_phase=0)
    home.wait = lambda predicate, *args: predicate()
    home.node = SimpleNamespace(get_service_names_and_types=lambda: [('/rho/inference_command', ['interfaces/srv/InferenceCommand'])])
    home.call = Mock(return_value=SimpleNamespace(success=False, message='hold failed'))
    with pytest.raises(RuntimeError, match='Cannot stop /rho'):
        home.stop()
    assert home.call.call_args.args[1] == '/rho/inference_command'


def test_cancel_request_does_not_report_ready(api):
    api.write_status(status='running', stage='Returning home')
    api.cancel()
    assert api.CANCEL.exists()
    assert api.status()['status'] == 'running'


def test_preflight_clamps_small_lift_offset_and_rejects_bad_targets_before_any_motion(worker, api, monkeypatch):
    import copy
    import types
    action_clients = []
    class Client:
        def __init__(self, *args): action_clients.append(self)
        def server_is_ready(self): return True
    monkeypatch.setitem(sys.modules, 'rclpy.action', SimpleNamespace(ActionClient=Client))
    monkeypatch.setitem(sys.modules, 'control_msgs.action', SimpleNamespace(FollowJointTrajectory=object))
    monkeypatch.setitem(sys.modules, 'rcl_interfaces.srv', SimpleNamespace(GetParameters=SimpleNamespace(Request=lambda **kw: SimpleNamespace(**kw))))
    home = worker.Home.__new__(worker.Home)
    home.profile = copy.deepcopy(api.PROFILES['ffw_sh5_rev1'])
    home.states = {n: v for g in home.profile['groups'] for n, v in zip(g['joint_names'], g['target'])}
    home.state_at = worker.time.monotonic()
    home.node = object()
    home.clients = []
    home.wait = lambda predicate, *args: None
    xml = '<robot>' + ''.join(f'<joint name="{n}"><limit lower="-10" upper="{0 if n == "lift_joint" else 10}"/></joint>' for n in home.states) + '</robot>'
    home.call = lambda *args: SimpleNamespace(values=[SimpleNamespace(string_value=xml)])
    home.preflight()
    lift = next(g for g in home.profile['groups'] if g['joint_names'] == ['lift_joint'])
    assert lift['target'] == [0.0]
    assert len(home.clients) == 5
    home.profile['groups'][0]['target'][0] = float('nan')
    with pytest.raises(RuntimeError, match='Invalid feedback'):
        home.preflight()


def test_cancellation_and_stale_feedback_abort_motion(worker, api):
    home = worker.Home.__new__(worker.Home)
    home.goals = [object()]
    home.state_at = worker.time.monotonic() - 2
    with pytest.raises(RuntimeError, match='stale'):
        home.check()
    home.goals = []
    home.cancelled = True
    with pytest.raises(RuntimeError, match='cancelled'):
        home.check()


@pytest.mark.parametrize('name,target,feedback,accepted', [
    ('head_joint1', .78, .83, True),
    ('head_joint1', .68, .831, False),
    ('head_joint1', .83, .72, False),
    ('head_joint2', 0., .83, False),
    ('lift_joint', .001424609375, 0., True),
    ('arm_l_joint1', .081, 0., False),
    ('finger_l_joint1', .30, -.80, True),
    ('finger_r_joint20', -.80, .30, True),
    ('finger_l_joint1', .301, 0., False),
    ('finger_r_joint20', -.801, 0., False),
    ('finger_l_joint1', 0., .301, False),
    ('finger_r_joint20', 0., -.801, False),
])
def test_preflight_limit_margins_and_missing_feedback(worker, monkeypatch, name, target, feedback, accepted):
    from types import ModuleType
    def module(name, **values):
        value = ModuleType(name)
        value.__dict__.update(values)
        monkeypatch.setitem(sys.modules, name, value)
    class Action:
        def __init__(self, *args): pass
        def server_is_ready(self): return True
    module('rcl_interfaces.srv', GetParameters=SimpleNamespace(Request=lambda **kw: kw))
    module('rclpy.action', ActionClient=Action)
    module('control_msgs.action', FollowJointTrajectory=object)
    home = worker.Home.__new__(worker.Home)
    tolerance = .20 if name.startswith('finger_') else .08 if name.startswith('arm_') else .02
    group = {'action': '/test', 'joint_names': [name], 'target': [target], 'tolerance': tolerance}
    home.profile = {'groups': [group]}
    home.states = {name: feedback}
    home.node = object()
    home.clients = []
    home.wait = lambda *args: None
    upper = .6951 if name == "head_joint1" else 0.
    xml = f'<robot><joint name="{name}"><limit lower="-0.5" upper="{upper}"/></joint></robot>'
    home.call = lambda *args: SimpleNamespace(values=[SimpleNamespace(string_value=xml)])
    if not accepted:
        with pytest.raises(RuntimeError, match=name):
            home.preflight()
        return
    home.preflight()
    assert group['target'] == ([.78] if name == 'head_joint1' and target == .78 else [min(upper, max(-.5, target))])
    assert group['tolerance'] == tolerance
    home.states.clear()
    with pytest.raises(RuntimeError, match='Invalid feedback'):
        home.preflight()


def test_task943_request_selects_the_task943_worker_profile(api, monkeypatch):
    captured = []
    def spawn(command, **kwargs):
        captured.append(command)
        return SimpleNamespace(poll=lambda: None, wait=lambda: api.write_status(status='ready') or 0)
    class ImmediateThread:
        def __init__(self, target, **kwargs): self.target = target
        def start(self): self.target()
    monkeypatch.setattr(api.subprocess, 'Popen', spawn)
    monkeypatch.setattr(api.threading, 'Thread', ImmediateThread)
    api.start(api.HomeRequest(robot_type='ffw_sh5_rev1', pose='Task943'))
    assert captured[0][-2:] == ['ffw_sh5_rev1', 'Task943']
    assert api.status()['status'] == 'ready'


def test_launch_shell_forwards_selected_pose_to_the_worker(api, monkeypatch, tmp_path):
    import subprocess
    captured = []
    def spawn(command, **kwargs):
        captured.append(command)
        return SimpleNamespace(poll=lambda: None, wait=lambda: api.write_status(status='ready') or 0)
    class ImmediateThread:
        def __init__(self, target, **kwargs): self.target = target
        def start(self): self.target()
    with monkeypatch.context() as context:
        context.setattr(api.subprocess, 'Popen', spawn)
        context.setattr(api.threading, 'Thread', ImmediateThread)
        api.start(api.HomeRequest(robot_type='ffw_sh5_rev1', pose='Task943'))
    probe = tmp_path / 'argv_probe.py'
    probe.write_text('import sys,json; print(json.dumps(sys.argv[1:]))')
    command = captured[0]
    command[4] = str(probe)
    result = subprocess.run(command, check=True, capture_output=True, text=True)
    assert json.loads(result.stdout.strip()) == ['ffw_sh5_rev1', 'Task943']
