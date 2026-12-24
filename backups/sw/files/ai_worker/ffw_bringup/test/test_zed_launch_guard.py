import os
from pathlib import Path
import select
import shlex
import subprocess
import sys

from ffw_bringup.zed_launch_guard import container_options, existing_container


def test_duplicate_launch_cannot_start_container_and_lock_releases_on_exit(tmp_path):
    first_name, first_prefix = container_options('/zed', 199, tmp_path)
    second_name, second_prefix = container_options('zed', 199, tmp_path)
    assert first_name != second_name  # Old and new load services cannot collide.
    env = {**os.environ, 'PYTHONPATH': str(Path(__file__).resolve().parents[1])}
    owner = subprocess.Popen(shlex.split(first_prefix) + [sys.executable, '-u', '-c',
        'import signal; print("ready"); signal.pause()'], stdout=subprocess.PIPE, env=env)
    try:
        assert select.select([owner.stdout], [], [], 5)[0]
        assert owner.stdout.readline() == b'ready\n'
        second = subprocess.run(shlex.split(second_prefix) + [sys.executable, '-c',
            'raise SystemExit(99)'], capture_output=True, env=env, timeout=5)
        assert second.returncode == 73
        assert b'another launch owns' in second.stderr
        assert owner.poll() is None
    finally:
        owner.terminate()
        owner.wait(timeout=5)
    restarted = subprocess.run(shlex.split(second_prefix) + [sys.executable, '-c',
        'raise SystemExit(0)'], env=env, timeout=5)
    assert restarted.returncode == 0


def test_legacy_container_is_found_without_confusing_other_domains_or_namespaces(tmp_path):
    proc = tmp_path / '23730'
    proc.mkdir()
    (proc / 'cmdline').write_bytes(
        b'/opt/ros/jazzy/lib/rclcpp_components/component_container_isolated\0'
        b'--ros-args\0-r\0__node:=zed_container\0-r\0__ns:=/zed\0')
    (proc / 'environ').write_bytes(b'ROS_DOMAIN_ID=30\0')
    assert existing_container('zed', 30, tmp_path) == 23730
    assert existing_container('/zed', 30, tmp_path) == 23730
    assert existing_container('/zed', 199, tmp_path) is None
    assert existing_container('/other_camera', 30, tmp_path) is None
