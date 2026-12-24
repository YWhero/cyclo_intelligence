"""Run in groot_server with the engine-process PYTHONPATH and an idle GPU."""
from pathlib import Path
path=Path("/workspace/model/groot/RobotisSW/GR00T-N1.7-SH5-1059-1060-ThreeCam-GuidedVLA-20261213")
from runtime.checkpoint_runtime import checkpoint_runtime
from runtime.guidedvla import guided_source
import time, logging, json
logging.basicConfig(level=logging.INFO)
assert checkpoint_runtime(path)=="guidedvla"
start=time.monotonic()
with guided_source(path):
    from runtime.inference_engine import GR00TInference
    import torch, policy, numpy as np
    print('free',torch.cuda.mem_get_info(),flush=True)
    engine=GR00TInference(guided=True)
    actor=engine.policy=engine.load_checkpoint(str(path))
    engine.init_policy_info(str(path))
    print('load seconds',time.monotonic()-start,'alloc',torch.cuda.memory_allocated())
    task='right first tape'
    obs=engine.build_synthetic_observation(task)
    rng=np.random.default_rng(44)
    for value in obs['video'].values():value[:]=rng.integers(0,256,size=value.shape,dtype=np.uint8)
    from runtime.vlm_attention import predict_with_preview
    for i in range(4):
        torch.manual_seed(102)
        t=time.monotonic()
        action,info=predict_with_preview(actor,obs,engine.logger,Path('/tmp/guided-test.json'))
        result=engine.postprocess_action(action)
        assert result["success"] and (result['chunk_size'],result['action_dim'])==(40,54),result
        print(i, time.monotonic()-t,info, torch.cuda.max_memory_allocated(),torch.cuda.mem_get_info())
    print('views',[v['camera'] for v in json.loads(Path('/tmp/guided-test.json').read_text())['views']])
    torch.manual_seed(102)
    ref=policy.predict(actor.guided,actor.processor,{k:v[0,0] for k,v in obs['video'].items()},{k:v[0] for k,v in obs['state'].items()},task)
    print('max diff', {k:np.max(np.abs(v[0]-ref[k])) for k,v in action.items()})
    for k,v in action.items():np.testing.assert_allclose(v[0],ref[k],atol=1e-5)

