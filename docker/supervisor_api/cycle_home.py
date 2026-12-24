"""Policy-independent home jobs. The worker owns the shared robot-preparation lock."""
import json
import os
from pathlib import Path
import subprocess
import threading

from fastapi import APIRouter, HTTPException
from pydantic import BaseModel

router = APIRouter(prefix='/inference/cycle-home', tags=['inference'])
TASK_PROFILES = json.loads(Path(__file__).with_name('vitacformer_start_profiles.json').read_text())
# Same captured Open Hand preset as UI utils/inferencePoseControl.js (2026-12-09).
# Keep task preparation profiles on disk intact; Cycle Home opens both hands
# and leaves the head at its current pose.
OPEN_RIGHT_HAND = [
    0.02147573103019207, -1.5186409800069918, 0.013805827090763945, 0.004601942363450018,
    0.07056311624253242, 0.012271846302878142, 0.02454369260596323, 0.009203884727106981,
    0.06135923151521849, -0.001533980788092748, 0.019941750242306266, 0.007669903939221179,
    0.046019423636362244, 0.019941750242306266, 0.02147573103019207, 0.009203884727106981,
    0.049087385212133405, 0.0030679615755642153, 0.02300971181807787, 0.007669903939221179,
]
# Reflection across Y reverses the SH5 X/Z axes and retains the Y axes.
OPEN_LEFT_HAND = [-value if i in (0, 1, 2, 3, 4, 8, 12, 16) else value
                  for i, value in enumerate(OPEN_RIGHT_HAND)]
for profile in TASK_PROFILES.values():
    profile['groups'] = [
        group for group in profile['groups']
        if group['action'] != '/head_controller/follow_joint_trajectory'
    ]
    for group in profile['groups']:
        for side, values in (('l', OPEN_LEFT_HAND), ('r', OPEN_RIGHT_HAND)):
            if group['action'] == f'/hand_{side}_controller/follow_joint_trajectory':
                positions = {f'finger_{side}_joint{i + 1}': value for i, value in enumerate(values)}
                group['target'] = [positions[name] for name in group['joint_names']]
                # Confirm the new target after preflight clamps it to joint limits.
                group.pop('measured', None)
PROFILES = {'ffw_sh5_rev1': TASK_PROFILES['Task905']}
STATE = Path('/dev/shm/cyclo-cycle-home.json')
CANCEL = Path('/dev/shm/cyclo-cycle-home.cancel')
LOCK = Path('/dev/shm/cyclo-vitacformer-prepare.lock')
_mutex = threading.Lock()
_process = None


def write_status(**payload):
    temporary = STATE.with_suffix('.tmp')
    temporary.write_text(json.dumps(payload))
    temporary.replace(STATE)


def read_status():
    try:
        return json.loads(STATE.read_text())
    except (OSError, ValueError):
        return {'status': 'idle'}


@router.get('')
def status():
    return {**read_status(), 'supported_robots': list(PROFILES)}


class HomeRequest(BaseModel):
    robot_type: str
    pose: str = 'Task905'


@router.post('')
def start(request: HomeRequest):
    import fcntl
    global _process
    if request.pose not in TASK_PROFILES:
        raise HTTPException(400, 'Unknown task pose')
    if request.robot_type not in PROFILES:
        raise HTTPException(400, 'No configured Cycle Home pose for this robot')
    with _mutex:
        if _process is not None and _process.poll() is None:
            raise HTTPException(409, 'Cycle Home is already running')
        guard = open(LOCK, 'a')
        try:
            fcntl.flock(guard, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            guard.close()
            raise HTTPException(409, 'Robot preparation is already running')
        CANCEL.unlink(missing_ok=True)
        write_status(status='running', robot_type=request.robot_type, pose=request.pose, stage='Stopping inference')
        log = open('/tmp/cyclo-cycle-home.log', 'w')
        try:
            _process = subprocess.Popen(
                ['bash', '-c', 'source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash && exec /opt/venv/bin/python "$1" "$2" "$3"',
                 'cycle-home', str(Path(__file__).with_name('cycle_home_worker.py')), request.robot_type, request.pose],
                stdout=log, stderr=subprocess.STDOUT, pass_fds=(guard.fileno(),),
                env={**os.environ, 'ROS_DOMAIN_ID': os.environ.get('ROS_DOMAIN_ID', '30'),
                     'RMW_IMPLEMENTATION': os.environ.get('RMW_IMPLEMENTATION', 'rmw_zenoh_cpp')})
        except Exception:
            guard.close()
            log.close()
            write_status(status='failed', stage='Could not launch Cycle Home')
            raise
        process = _process

        def finish():
            try:
                code = process.wait()
                if code and read_status().get('status') == 'running':
                    write_status(status='failed', stage='Cycle Home worker failed; check /tmp/cyclo-cycle-home.log')
            finally:
                guard.close()
                log.close()
        threading.Thread(target=finish, daemon=True).start()
    return status()


@router.post('/cancel')
def cancel():
    CANCEL.touch()
    return {'status': 'cancelling'}
