"""Exercise the complete teaching transaction without connecting to a robot."""

from unittest.mock import Mock

import numpy as np
import pytest

from fastapi import FastAPI
from fastapi.testclient import TestClient

from supervisor_api import docking
from shared.docking.geometry import line_candidates

app = FastAPI()
app.include_router(docking.router)


@pytest.fixture()
def api(tmp_path, monkeypatch):
    monkeypatch.setenv('CYCLO_DOCKING_DIR', str(tmp_path))
    monkeypatch.delenv('CYCLO_DOCK_MOTION', raising=False)
    pytest.importorskip('rclpy')
    sensors = docking._lib('sensors')
    points = np.vstack(
        [np.linspace([1.0, -0.5], [1.0, 0.5], 60), np.linspace([0.7, -2], [-0.5, -2], 60)]
    )
    frame = dict(kind='LidarDock', points=points, lines=line_candidates(points))
    monkeypatch.setattr(sensors, 'capture', lambda kind, count=1: [frame] * count)
    with TestClient(app) as client:
        yield client
    for token in list(docking._cache):
        docking.discard(token)


def test_validation_and_immutable_revision(api):
    def post(op, expected=200, **body):
        r = api.post('/docking/LidarDock/' + op, json=body)
        assert r.status_code == expected, r.text
        return r.json()

    cap = post('capture')
    post('teach', 422, capture=cap['token'], selection=[0, 0])
    token = post('teach', capture=cap['token'], selection=[0, 1])['token']
    assert list(docking._cache) == [token]
    post('save', 422, token=token, name='Test', settings={})
    assert post('validate', token=token, settings={})['stable']
    post('save', 422, token=token, name='Test', settings={'x_mm': 12})
    record = post('save', token=token, name='Test', settings={})
    key = record['id']
    assert api.get('/docking/targets/LidarDock').json()['targets'] == [record]
    assert not api.get('/docking/targets/VisionDock').json()['targets']
    assert api.post('/docking/VisionDock/open', json={'id': key}).status_code == 422
    assert not docking._cache
    draft = post('open', id=key)['token']
    shot = post('capture')['token']
    new = post('capture', capture=shot)['token']
    assert set(docking._cache) == {draft, new}
    post('release', token=draft, capture=new)
    assert not docking._cache
    assert post('open', id=key)['name'] == 'Test'


def test_expiry_without_another_capture(api, monkeypatch):
    timer = Mock()
    monkeypatch.setattr(docking.threading, 'Timer', timer)
    token = docking.put({'frame': {}})
    seconds, callback = timer.call_args.args
    assert seconds == 900
    timer.return_value.start.assert_called_once()
    callback(*timer.call_args.kwargs['args'])
    assert token not in docking._cache


def test_scan_only_skipped_for_vision_teaching(api, monkeypatch):
    sensors = docking._lib('sensors')
    monkeypatch.setattr(sensors, 'Buffer', Mock())
    monkeypatch.setattr(sensors, 'TransformListener', Mock())
    for kind in ('LidarDock', 'VisionDock'):
        for teaching in (True, False):
            data = sensors.Sensors(Mock(), kind, teaching=teaching)
            assert ('scan' in data.samples) == (kind == 'LidarDock' or not teaching)
            assert ('right' in data.samples) == (kind == 'VisionDock' and teaching)
            data.close()


def test_loader_and_default_no_motion(api):
    loader = pytest.importorskip('orchestrator.bt.bt_nodes_loader')
    from shared.docking import targets
    capture = docking._lib('sensors').capture

    record = targets.save(targets.teach('LidarDock', capture('LidarDock')[0], [0, 1]), 'Station')
    node = Mock()
    xml = (
        '<root main_tree_to_execute="T"><BehaviorTree ID="T"><LidarDock '
        f'target="{record["id"]}" timeout="60.0"/></BehaviorTree></root>'
    )
    tree = loader.TreeLoader(node)
    for wrong in [xml.replace('LidarDock', 'VisionDock'), xml.replace('60.0', '181')]:
        with pytest.raises(ValueError):
            tree.load_tree_from_string(wrong)
    dock = tree.load_tree_from_string(xml)
    assert dock.tick().name == 'FAILURE'
    node.create_publisher.assert_not_called()
    node.create_subscription.assert_not_called()


@pytest.mark.parametrize('stop', ['navigation', 'watchdog', 'obstacle'])
def test_mock_control_and_stop(api, monkeypatch, stop):
    """No ROS graph. An active navigation goal must brake an ongoing action."""
    runtime = pytest.importorskip('orchestrator.bt.actions._dock_runtime')
    from shared.docking import targets
    from concurrent.futures import Future

    capture = docking._lib('sensors').capture

    action = Mock()
    action.record = targets.teach('LidarDock', capture('LidarDock')[0], [0, 1])
    action.timeout = 60.0
    rt = runtime.DockRuntime(action)
    rt.control = runtime.Controller(action.record['settings'])
    rt.radius = 0.4
    rt.acquired = rt.fine = True
    rt.pub = Mock()
    rt.start_time = rt.last_tick = runtime.time.monotonic()
    rt.expires = 0
    rt.last = 21.0
    rt.sensors = Mock()
    rt.sensors.now.return_value = 21.01
    angles = np.linspace(-np.pi, np.pi, 180)
    rt.sensors.scan.return_value = Mock(), np.array([np.cos(angles), np.sin(angles)]).T
    monkeypatch.setattr(runtime, 'stamp', lambda msg: 21.0)
    monkeypatch.setattr(runtime, 'stopped', lambda msg: True)
    error = np.array([0.13, 0.0, 0.0])
    rt.control.update(error, 20.9, True, False)
    rt.job = Future()
    rt.job.set_result((error, {}))
    pub = rt.pub
    assert not rt.step()
    assert pub.publish.call_args.args[0].linear.x == 0.1
    deadline = rt.expires
    assert not rt.step()
    assert rt.expires == deadline and pub.publish.call_count == 1
    if stop == 'obstacle':
        rt.sensors.scan.return_value[1][:] *= 0.4
        assert rt.tick().name == 'FAILURE'
        assert pub.publish.call_args.args[0].linear.x == 0
        return
    if stop == 'navigation':
        rt.nav['follow_path'] = True
        assert rt.tick().name == 'FAILURE'
        assert pub.publish.call_args.args[0].linear.x == 0
        action.node.destroy_publisher.assert_called_once_with(pub)
        return

    zero_sent = runtime.threading.Event()
    pub.publish.side_effect = lambda msg: zero_sent.set()
    rt.shutdown = False
    rt.watch = runtime.threading.Thread(target=rt.watchdog, daemon=True)
    rt.watch.start()
    assert zero_sent.wait(timeout=0.5)
    assert pub.publish.call_count == 2 and pub.publish.call_args.args[0].linear.x == 0
    assert not rt.step()
    rt.sensors.frame.assert_not_called()
    rt.sensors.now.return_value = 21.21
    monkeypatch.setattr(runtime, 'stamp', lambda msg: 21.2)
    rt.sensors.scan.reset_mock()
    rt.worker = Mock()
    rt.sensors.frame.return_value = {'stamp': 21.2}
    assert not rt.step()
    rt.sensors.scan.assert_called_once_with()
    rt.sensors.frame.assert_called_once_with(scan=rt.sensors.scan.return_value)
    rt.reset()
    action.node.destroy_publisher.assert_called_once_with(pub)
