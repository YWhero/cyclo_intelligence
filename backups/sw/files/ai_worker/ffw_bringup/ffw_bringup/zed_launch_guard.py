"""Keep each ZED container owned by one launch and reject duplicate camera starts."""
import fcntl
import hashlib
import os
from pathlib import Path
import shlex
import sys
import uuid


def existing_container(namespace, domain=None, proc_root=Path('/proc')):
    """Also recognize older, unlocked containers during an upgrade."""
    domain = str(domain if domain is not None else os.environ.get('ROS_DOMAIN_ID', '0'))
    namespace = '/' + namespace.strip('/')
    for entry in proc_root.iterdir():
        if not entry.name.isdigit():
            continue
        try:
            argv = (entry / 'cmdline').read_bytes().decode().rstrip('\0').split('\0')
            if not argv or Path(argv[0]).name not in ('component_container', 'component_container_isolated'):
                continue
            if not any(arg.startswith('__node:=zed_container') for arg in argv):
                continue
            if '__ns:=' + namespace not in argv:
                continue
            env = dict(item.split(b'=', 1) for item in
                       (entry / 'environ').read_bytes().split(b'\0') if b'=' in item)
            if env.get(b'ROS_DOMAIN_ID', b'0').decode() == domain:
                return int(entry.name)
        except (OSError, UnicodeError, ValueError):
            continue
    return None


def container_options(namespace, domain=None, lock_dir=Path('/dev/shm')):
    domain = str(domain if domain is not None else os.environ.get('ROS_DOMAIN_ID', '0'))
    key = hashlib.sha256(f'{domain}:/{namespace.strip("/")}'.encode()).hexdigest()[:20]
    # A unique service name prevents LoadComposableNodes from addressing an old container.
    name = 'zed_container_' + uuid.uuid4().hex[:12]
    prefix = shlex.join([sys.executable, '-m', __name__, str(lock_dir / f'ffw-zed-{key}.lock')])
    return name, prefix


def main():
    lock_path, *command = sys.argv[1:]
    if not command:
        raise SystemExit('Missing ZED container command')
    # Keep the lock across exec, including abrupt launch-parent termination.
    with open(lock_path, 'a') as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            print('ZED camera startup refused: another launch owns this camera namespace.',
                  file=sys.stderr, flush=True)
            raise SystemExit(73)
        os.set_inheritable(lock.fileno(), True)
        os.execvp(command[0], command)


if __name__ == '__main__':
    main()
