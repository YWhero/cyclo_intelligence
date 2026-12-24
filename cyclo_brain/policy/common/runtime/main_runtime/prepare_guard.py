"""Prevent inference while UI preparation owns the robot."""
import fcntl

def require_prepared(task, path='/dev/shm/cyclo-vitacformer-prepared.json'):
    with open('/dev/shm/cyclo-vitacformer-prepare.lock', 'a') as guard:
        try:fcntl.flock(guard,fcntl.LOCK_SH|fcntl.LOCK_NB)
        except BlockingIOError:raise ValueError('Robot task preparation is in progress')
