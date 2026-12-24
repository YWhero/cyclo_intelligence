"""SW-wide CATD control. The observer outlives policy stop/load cycles."""
import os
from pathlib import Path
import subprocess
import sys
from threading import Lock
import time
from typing import Literal

from fastapi import APIRouter, HTTPException
from pydantic import BaseModel

SDK = Path(os.environ.get('ROBOT_CLIENT_SDK_PATH',
           '/root/ros2_ws/src/cyclo_intelligence/cyclo_brain/sdk/robot_client'))
if not SDK.is_dir():
    SDK = Path(__file__).resolve().parents[2] / "cyclo_brain/sdk/robot_client"
sys.path.insert(0, str(SDK))
import catd_stream

router = APIRouter(prefix='/inference/catd')
guard = Lock()
worker = None


class Config(BaseModel):
    enabled: bool = False
    mode: Literal['g2_l2_urdf', 'catd_l2', 'nogate', 'lptn'] = 'g2_l2_urdf'
    anchor: Literal['zero_anchored', 'cold_recenter'] = 'zero_anchored'
    reset_on_policy_start: bool = False


settings = Config()


def idle():
    return {**settings.model_dump(), 'ready': False, 'stale': True, 'gf': [], 'errors': {}}


def call(**message):
    try:
        return catd_stream.request(**message)
    except RuntimeError as exc:
        raise HTTPException(503, str(exc)) from exc


def launch():
    global worker
    catd_stream.ROOT.mkdir(parents=True, exist_ok=True)
    catd_stream.SOCKET.unlink(missing_ok=True)
    worker = subprocess.Popen([sys.executable, str(Path(__file__).with_name('catd_worker.py'))],
                              env={**os.environ, 'CYCLO_CATD_PARENT_PID': str(os.getpid()),
                                   'OMP_NUM_THREADS': '1', 'OPENBLAS_NUM_THREADS': '1', 'PYTHONPATH': str(SDK) + os.pathsep + os.getenv('PYTHONPATH', '')})


def startup():
    catd_stream.ENABLED.unlink(missing_ok=True)
    launch()


def shutdown():
    global worker
    with guard:
        if worker is not None and worker.poll() is None:
            worker.terminate()
            try:
                worker.wait(timeout=5)
            except subprocess.TimeoutExpired:
                worker.kill()
                worker.wait()
        worker = None
        catd_stream.ENABLED.unlink(missing_ok=True)


@router.get('')
def status():
    with guard:
        if worker is not None and worker.poll() is None and catd_stream.SOCKET.exists():
            return call(op='status')
        if catd_stream.ENABLED.is_file():
            raise HTTPException(503, 'CATD observer stopped. Retry ON or select OFF.')
        return idle()


@router.put('')
def configure(config: Config):
    global settings, worker
    with guard:
        if worker is None or worker.poll() is not None:
            if not config.enabled:
                catd_stream.ENABLED.unlink(missing_ok=True)
                settings = config
                return idle()
            launch()
        if not catd_stream.SOCKET.exists():
            deadline = time.monotonic() + 20
            while time.monotonic() < deadline and worker.poll() is None:
                try:
                    catd_stream.request(op='status')
                    break
                except RuntimeError:
                    time.sleep(.05)
            else:
                if worker.poll() is None:
                    worker.terminate()
                    worker.wait()
                raise HTTPException(503, 'CATD startup failed. Check the Task 1059 bundle and supervisor log.')
        result = call(op='configure', config=config.model_dump())
        settings = config
        return result


@router.post('/reset')
def reset():
    with guard:
        return call(op='reset')
