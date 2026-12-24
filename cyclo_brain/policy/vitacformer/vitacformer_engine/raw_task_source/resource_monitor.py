"""Read-only cgroup resource observation for this allocated container."""
from pathlib import Path


def cgroup_snapshot():
    record = next(line for line in Path('/proc/self/cgroup').read_text().splitlines() if line.startswith('0::'))
    leaf = Path('/sys/fs/cgroup') / record.split('::',1)[1].lstrip('/')
    for p in (leaf,*leaf.parents):
        try:
            value=(p/'memory.max').read_text().strip()
            if value=='max':continue
            limit=int(value)
            current=int((p/'memory.current').read_text())
            stat={k:int(v) for k,v in (line.split() for line in (p/'memory.stat').read_text().splitlines())}
            events={k:int(v) for k,v in (line.split() for line in (p/'memory.events').read_text().splitlines())}
            quota=(p/'cpu.max').read_text().split()
            return {'path':str(p),'limit_bytes':limit,'current_bytes':current,
                'inactive_file_bytes':stat.get('inactive_file',0),
                'noninactive_bytes':current-stat.get('inactive_file',0),
                'shmem_bytes':stat.get('shmem',0),'oom_kill':events['oom_kill'],
                'cpu_quota_cores':None if quota[0]=='max' else int(quota[0])/int(quota[1])}
        except (OSError,ValueError):continue
    return None
