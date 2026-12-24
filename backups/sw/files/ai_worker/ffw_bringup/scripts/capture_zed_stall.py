#!/usr/bin/env python3
"""Capture a ZED stall before restarting it; does not restart any ROS process.

Run on the Docker host. GDB briefly pauses only the selected camera container
process. Two dumps distinguish persistent blocking from normal contention.
"""
import argparse
import datetime
import json
from pathlib import Path
import subprocess
import time


def docker(container, *args, timeout=30):
    result = subprocess.run(['docker', 'exec', container, *args],
                            capture_output=True, text=True, timeout=timeout)
    return result.returncode, result.stdout + result.stderr


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--container', default='aiworker_sw_container')
    parser.add_argument('--output', type=Path, default=Path('/mnt/ssd/artifacts/zed-stalls'))
    args = parser.parse_args()
    code, processes = docker(args.container, 'ps', '-eo', 'pid,args')
    if code:
        raise SystemExit(processes)
    cameras = [line.split(None, 1) for line in processes.splitlines()
               if 'component_container_isolated' in line and '__node:=zed_container' in line]
    if len(cameras) != 1:
        raise SystemExit(f'Expected exactly one ZED process; found {len(cameras)}. No debugger attached.')
    pid, command = cameras[0]
    stamp = datetime.datetime.now(datetime.timezone.utc).strftime('%Y%m%dT%H%M%SZ')
    target = args.output / stamp
    target.mkdir(parents=True, exist_ok=False)
    (target / 'processes.txt').write_text(processes)
    (target / 'metadata.json').write_text(json.dumps({'container': args.container, 'pid': int(pid),
        'command': command, 'time_utc': stamp}, indent=2))
    for index in range(2):
        if index:
            time.sleep(5)
        # Do not attach to a reused PID if the camera was restarted between samples.
        code, current = docker(args.container, 'ps', '-p', pid, '-o', 'args=')
        if code or current.strip() != command.strip():
            raise SystemExit(f'Camera changed; first evidence is saved at {target}')
        code, dump = docker(args.container, 'gdb', '-batch', '-p', pid,
                            '-ex', 'set pagination off', '-ex', 'info proc mappings',
                            '-ex', 'thread apply all bt 35',
                            '-ex', 'thread apply all info registers x0 x1 x2 x19 x20 x21 x22',
                            '-ex', 'detach', timeout=45)
        (target / f'stack-{index + 1}.txt').write_text(dump)
        print(f'Saved {target}/stack-{index + 1}.txt (gdb exit {code})', flush=True)
    code, versions = docker(args.container, 'dpkg-query', '-W', 'ros-jazzy-rmw-zenoh-cpp', 'ros-jazzy-zenoh-cpp-vendor')
    (target / 'versions.txt').write_text(versions)
    print(f'Capture complete: {target}. No restart was performed.')


if __name__ == '__main__':
    main()
