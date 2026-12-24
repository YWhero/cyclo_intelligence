import subprocess

import pytest

from ffw_bringup import bringdown_navigation as nav
from ffw_bringup.bringdown import acquire_parking_control, target_launch


NAV = ['/usr/bin/python3', '/opt/ros/jazzy/bin/ros2', 'launch',
       'ffw_navigation', 'navigation.launch.py', 'map_name:=map_1201']


def test_matches_navigation_without_matching_follower_or_shell_text():
    assert nav.navigation_launch(NAV)
    assert nav.navigation_launch(['ros2', 'launch', 'nav2_bringup', 'navigation_launch.py'])
    assert not nav.navigation_launch(['bash', '-c', ' '.join(NAV)])
    assert not nav.navigation_launch(['ros2', 'launch', 'ffw_bringup', 'ffw_sh5_follower_ai.launch.py'])
    assert target_launch(['ros2', 'launch', 'ffw_bringup', 'camera_zed.launch.py'])


def test_supervised_navigation_is_disabled_before_process_cleanup(monkeypatch):
    processes = {43: (1, 'supervisor', ['s6-supervise', 'ai_worker_navigation']),
                 100: (43, 'nav_start', NAV), 200: (1, 'other_domain', NAV)}
    calls = []
    monkeypatch.setattr(nav.subprocess, 'run', lambda command, **kw: calls.append(command))
    def stop(roots):
        assert calls[0][:2] == ['/command/s6-svc', '-d']
        assert calls[1][:2] == ['/command/s6-svwait', '-D']
        assert roots == {100: 'nav_start'}
        processes.pop(100)
    nav.stop_navigation(30, lambda: processes, lambda pid, domain: pid == 100, stop, lambda _: None)
    assert 200 in processes


def test_manual_navigation_stops_without_requiring_s6(monkeypatch):
    processes = {100: (1, 'nav_start', NAV)}
    monkeypatch.setattr(nav.subprocess, 'run', lambda *a, **kw: pytest.fail('Manual launch has no s6 owner'))
    def stop(roots):
        assert roots == {100: 'nav_start'}
        processes.clear()
    nav.stop_navigation(30, lambda: processes, lambda *_: True, stop, lambda _: None)


def test_navigation_stop_failure_prevents_parking_takeover(monkeypatch):
    from ffw_bringup import bringdown
    processes = {43: (1, 'supervisor', ['s6-supervise', 'ai_worker_navigation']),
                 100: (43, 'nav_start', NAV)}
    monkeypatch.setattr(bringdown, 'process_snapshot', lambda: processes)
    monkeypatch.setattr(bringdown, 'same_domain', lambda *_: True)
    def fail(*a, **kw):
        raise subprocess.TimeoutExpired('s6-svwait', 40)
    monkeypatch.setattr(nav.subprocess, 'run', fail)
    with pytest.raises(RuntimeError, match='parking cancelled'):
        acquire_parking_control(30, lambda: pytest.fail('Must not continue after failure'),
                                lambda: pytest.fail('Must not bypass publisher checks'), lambda _: None)


def test_restart_is_rejected_before_parking():
    processes = {100: (1, 'old', NAV)}
    def stop(_):
        processes.clear()
        processes[101] = (1, 'new', NAV)
    with pytest.raises(RuntimeError, match='Navigation restarted'):
        nav.stop_navigation(30, lambda: processes, lambda *_: True, stop, lambda _: None)
