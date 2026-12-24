"""Release local Navigation command publishers before SH5 parking."""
from pathlib import Path
import subprocess


def navigation_launch(argv):
    launches = {
        'ffw_navigation': {'navigation.launch.py', 'online_sync_launch.py'},
        'nav2_bringup': {'bringup_launch.py', 'navigation_launch.py'},
    }
    # ros2 may be an executable or a Python entry script, never a shell string.
    for index, token in enumerate(argv[:2]):
        if Path(token).name != 'ros2' or len(argv) < index + 4:
            continue
        command, package, launch_file = argv[index + 1:index + 4]
        if command == 'launch' and launch_file in launches.get(package, set()):
            return True
    return False


def stop_navigation(domain, snapshot, same_domain, stop_launches, log):
    processes = snapshot()
    roots = {pid: info[1] for pid, info in processes.items()
             if navigation_launch(info[2]) and same_domain(pid, domain)}
    if not roots:
        return
    log(f'Stopping Navigation before parking: {list(roots)}')
    supervised = False
    for pid in roots:
        parent = processes.get(processes[pid][0])
        if parent:
            argv = parent[2]
            supervised |= (len(argv) >= 2 and Path(argv[0]).name == 's6-supervise'
                           and argv[1] == 'ai_worker_navigation')
    if supervised:
        # Request the owning supervisor down so it cannot restart Navigation.
        # Wait for its finish script to reap the complete navigation process group.
        service = '/run/service/ai_worker_navigation'
        try:
            subprocess.run(['/command/s6-svc', '-d', service], check=True, timeout=5)
            subprocess.run(['/command/s6-svwait', '-D', '-t', '35000', service],
                           check=True, timeout=40)
        except (OSError, subprocess.SubprocessError) as exc:
            raise RuntimeError('Navigation service did not stop; parking cancelled') from exc
    # Also supports launches started manually, with PID/start-time validation.
    stop_launches(roots)
    remaining = [pid for pid, info in snapshot().items()
                 if navigation_launch(info[2]) and same_domain(pid, domain)]
    if remaining:
        raise RuntimeError(f'Navigation restarted during bringdown: {remaining}')
    log('Navigation stopped; waiting for command publisher discovery to clear.')
