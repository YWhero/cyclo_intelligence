"""Load the real checkpoint and infer synthetic inputs without any robot connection."""
import json
import sys
import time
from pathlib import Path
import numpy as np
import torch
from sh5.runtime import Runtime
from rho_engine.engine import validate_contract

path=Path(sys.argv[1])
validate_contract(path.parent)
t=time.monotonic()
runtime=Runtime(str(path))
print(f'Loaded in {time.monotonic()-t:.2f}s',flush=True)
s=runtime.stats
rows=[]
for task in (0,1):
    t=time.monotonic()
    actions=runtime.predict(np.asarray(s['state_mean'],dtype=np.float32),
                            np.asarray(s['tactile_mean'][:45],dtype=np.float32),
                            np.asarray(s['tactile_mean'][45:],dtype=np.float32),
                            np.zeros((720,1280,3),dtype=np.uint8),task)
    row={'task':task,'shape':list(actions.shape),'finite':bool(np.isfinite(actions).all()),
         'seconds':time.monotonic()-t,'min':float(actions.min()),'max':float(actions.max())}
    print(json.dumps(row),flush=True);rows.append(row)
print(json.dumps({'torch':torch.__version__,'device':torch.cuda.get_device_name(0),'results':rows}),flush=True)
