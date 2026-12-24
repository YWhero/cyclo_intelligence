"""Task preparation jobs. Only an explicit UI POST may start camera/robot changes."""
import asyncio,fcntl,json,os,subprocess,threading,time
from pathlib import Path
from fastapi import APIRouter,HTTPException

router=APIRouter(prefix='/vitacformer/tasks',tags=['vitacformer'])
STATE=Path('/workspace/config/vitacformer_prepare.json')
CANCEL=Path('/workspace/config/vitacformer_prepare.cancel')
SHARED_STATE=Path('/dev/shm/cyclo-vitacformer-prepared.json')
_lock=threading.Lock()
_process=None

def write_status(**payload):
    STATE.parent.mkdir(parents=True,exist_ok=True)
    data=json.dumps(dict(updated=time.time(),**payload))
    for path in (STATE,SHARED_STATE):
        tmp=path.with_suffix('.tmp');tmp.write_text(data);tmp.replace(path)

@router.get('/status')
def status():
    try:return json.loads(SHARED_STATE.read_text())
    except (OSError,ValueError):return {'status':'unprepared'}

@router.post('/{task}/prepare')
def prepare(task:str):
    global _process
    if task not in ('Task905','Task943'):raise HTTPException(400,'Unknown task')
    with _lock:
        if _process is not None and _process.poll() is None:raise HTTPException(409,'Preparation already running')
        guard=open('/dev/shm/cyclo-vitacformer-prepare.lock','a')
        try:fcntl.flock(guard,fcntl.LOCK_EX|fcntl.LOCK_NB)
        except BlockingIOError:
            guard.close();raise HTTPException(409,'Another NAM/SW preparation is running')
        CANCEL.parent.mkdir(parents=True,exist_ok=True);CANCEL.unlink(missing_ok=True)
        write_status(status='preparing',task=task,stage='Connecting to robot and camera')
        script=Path(__file__).with_name('vitacformer_prepare_worker.py')
        log=open('/tmp/vitacformer-prepare.log','w')
        try:
            _process=subprocess.Popen(['bash','-c','source /opt/ros/jazzy/setup.bash && source /root/ros2_ws/install/setup.bash && exec /opt/venv/bin/python "$1" "$2"', 'prepare',str(script),task],stdout=log,stderr=subprocess.STDOUT)
        except Exception:
            guard.close();log.close();write_status(status='failed',task=task,stage='Worker launch failed');raise
        process=_process
        def finish():
            try:
                code=process.wait(timeout=150)
                if code and status().get('status')=='preparing':write_status(status='failed',task=task,stage='Preparation failed; inspect /tmp/vitacformer-prepare.log')
            except subprocess.TimeoutExpired:
                CANCEL.touch();process.terminate()
                try:process.wait(timeout=20)
                except subprocess.TimeoutExpired:process.kill();process.wait()
                write_status(status='failed',task=task,stage='Preparation timed out')
            finally:log.close();guard.close()
        threading.Thread(target=finish,daemon=True).start()
    return status()

@router.post('/cancel')
def cancel():
    CANCEL.parent.mkdir(parents=True,exist_ok=True);CANCEL.touch()
    return {'status':'cancelling'}
