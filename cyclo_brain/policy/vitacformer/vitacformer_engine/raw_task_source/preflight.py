"""Real-data causal parity, gradient, reload, and intended-batch GPU checks."""
import copy
import json
from pathlib import Path
import tempfile
import shutil
import time
import cv2
import numpy as np
import torch
from torch.utils.data import DataLoader
import train
from task_data import ROOT,RUN,load_datasets
from sh5_data import STATE_OFFSETS,TACTILE_HISTORY_OFFSETS
from sh5_model import build_policy, training_forward, inference_forward
from training_common import atomic_json,atomic_torch_save,model_checkpoint,set_seed
from runtime import preprocess,Runtime

def main():
    torch.set_num_threads(2);set_seed(905943)
    td,vd,stats=load_datasets(augment=False)
    report={'train_anchors':len(td),'validation_anchors':len(vd),'preprocessing_parity':[]}
    # One real frame from each task, including video decode / image and all histories.
    for task in (0,1):
        i=int(np.where(vd.arrays.tasks[vd.anchors]==task)[0][0]);anchor=int(vd.anchors[i]);b=vd[i]
        episode=int(vd.arrays.episode_index[anchor]);frame=int(vd.arrays.frame_index[anchor])
        cap=cv2.VideoCapture(str(vd.arrays.video_files[episode]));cap.set(cv2.CAP_PROP_POS_FRAMES,frame)
        ok,bgr=cap.read();cap.release();assert ok
        rgb=cv2.cvtColor(bgr,cv2.COLOR_BGR2RGB)
        kwargs=dict(state_history=vd.arrays.state[anchor+STATE_OFFSETS],tactile_history=vd.arrays.tactile_raw[anchor+TACTILE_HISTORY_OFFSETS],image_rgb=rgb,task_id=task)
        bp=preprocess(**kwargs,stats=stats)
        errs={k:float((v[0]-b[k]).abs().max()) for k,v in bp.items()}
        assert max(errs.values())<1e-5,errs
        report['preprocessing_parity'].append({'task':task,'max_errors':errs})
    policy=build_policy(pretrained_backbone=True).cuda()
    torch.nn.init.zeros_(policy.model.tactile_head.weight);torch.nn.init.zeros_(policy.model.tactile_head.bias)
    opt=torch.optim.AdamW(policy.parameters(),lr=3e-5)
    b=next(iter(DataLoader(td,batch_size=4)))
    b={k:v.cuda() for k,v in b.items()}
    policy.eval()
    # Nonzero tactile residual head makes the posterior-leakage test nontrivial.
    with torch.no_grad():policy.model.tactile_head.weight.normal_(0,.01)
    def get_touch(actions):
        return policy.model(torch.cat((b['state'].flatten(1),b['task_onehot']),1),b['image'][:,None],None,
            b['tactile_history'].flatten(1),actions,torch.zeros(4,100,dtype=torch.bool,device='cuda'),
            b['tactile_future'],tactile_persistence=b['tactile_persistence'],use_gt_tactile=.5)[3]
    with torch.no_grad():
        t1=get_touch(b['action']);t2=get_touch(torch.randn_like(b['action'])*10)
        leakage=float((t1-t2).abs().max());assert leakage==0,leakage
    report['future_action_to_tactile_leakage_max']=leakage
    from sh5_model import _tactile_objective
    kw=dict(stats=stats,delta_weight=.25,contact_weight=.25,persistence_weight=.5,residual_weight=0.,
            static_weight=.5,inactive_weight=.5,consistency_weight=.25,raw_weight=1.)
    perfect=_tactile_objective(b['tactile_future'],b,**kw)
    assert float(perfect[0])<1e-4, float(perfect[0])
    wrong=_tactile_objective(b['tactile_future']+.25,b,**kw)
    assert float(wrong[0])>float(perfect[0])+.1
    report['balanced_tactile_loss_perfect_target']=float(perfect[0])
    report['balanced_tactile_loss_perturbed_target']=float(wrong[0])
    for prior in (False,True):
        opt.zero_grad(set_to_none=True);policy.train()
        with torch.autocast('cuda',dtype=torch.bfloat16):
            losses,_,_=training_forward(policy,b,stats=stats,teacher_forcing_ratio=.25,prior_action=prior,**train.CFG['loss'])
        if prior:
            ag=torch.autograd.grad(losses['action_objective'],policy.model.tactile_head.weight,retain_graph=True)[0]
            report['action_loss_to_future_tactile_head_gradient']=float(ag.float().norm())
            assert torch.isfinite(ag).all() and report['action_loss_to_future_tactile_head_gradient']>0
        losses['loss'].backward()
        grads={name:float(p.grad.norm()) for name,p in policy.named_parameters() if p.grad is not None and ('tactile_head.weight' in name or 'input_proj_tactile.weight' in name)}
        assert all(np.isfinite(v) and v>0 for v in grads.values()) and len(grads)==2,grads
        torch.nn.utils.clip_grad_norm_(policy.parameters(),1);opt.step()
        report[f'prior_action_{prior}']={'loss':float(losses['loss']),'tactile_gradients':grads}
    policy.eval()
    with tempfile.TemporaryDirectory(prefix='vitac_preflight_') as tmp:
        tmp=Path(tmp);(tmp/'checkpoints').mkdir();(tmp/'provenance').mkdir()
        shutil.copy2(RUN/'normalization_stats.pt',tmp/'normalization_stats.pt')
        original_run=train.RUN;train.RUN=tmp
        try:train.save_contract(policy)
        finally:train.RUN=original_run
        atomic_torch_save(model_checkpoint(policy,2,None,'preflight'),tmp/'checkpoints/best_model.pt')
        runtime=Runtime(tmp,device='cuda')
        ar,tr=runtime.predict(**kwargs)
        bp={k:v.cuda() for k,v in preprocess(**kwargs,stats=stats).items()}
        with torch.no_grad(),torch.autocast('cuda',dtype=torch.bfloat16):a,t=inference_forward(policy,bp,stats)
        expected=(a.float().cpu()*stats['action_std']+stats['action_mean'])[0].numpy()
        assert ar.shape==(100,54) and tr.shape==(18,180) and np.isfinite(ar).all() and np.isfinite(tr).all()
        report['checkpoint_reload_action_max_error']=float(np.max(np.abs(ar-expected)))
        assert report['checkpoint_reload_action_max_error']==0
        del runtime
    # Verify batch128 actually fits and has finite gradients before long launch.
    del b;opt.zero_grad(set_to_none=True);torch.cuda.empty_cache();torch.cuda.reset_peak_memory_stats()
    b={k:v.cuda() for k,v in next(iter(DataLoader(td,batch_size=128))).items()}
    policy.train();torch.cuda.synchronize();start=time.monotonic()
    with torch.autocast('cuda',dtype=torch.bfloat16):
        losses,_,_=training_forward(policy,b,stats=stats,teacher_forcing_ratio=.5,prior_action=False,**train.CFG['loss'])
    losses['loss'].backward();g=torch.nn.utils.clip_grad_norm_(policy.parameters(),1.)
    assert torch.isfinite(g) and torch.isfinite(losses['loss']);opt.step();torch.cuda.synchronize()
    report['batch128_step_seconds']=time.monotonic()-start
    report['batch128_peak_gpu_gib']=torch.cuda.max_memory_allocated()/2**30
    report['passed']=True
    atomic_json(RUN/'provenance/preflight.json',report);print(json.dumps(report,indent=2),flush=True)
if __name__=='__main__':main()
