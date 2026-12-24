"""Task905/943 ViTacFormer: held-out selection, resumable training, offline export."""
import argparse
from collections import defaultdict
import copy
import json
import math
import os
from pathlib import Path
import random
import shutil
import signal
import time
import traceback
import numpy as np
import torch
from torch.utils.data import DataLoader, WeightedRandomSampler, Subset
from tqdm import tqdm
from task_data import ROOT, RUN, DATA, JOINTS, load_datasets
from image_batch import prepare_images
from sh5_model import (MODEL_CONFIG, JOINT_LOWER, JOINT_UPPER, BRIDGE_CAPS, WARM_CAPS,
    build_policy, training_forward, inference_forward, optimizer_for, curriculum, lr_scale)
from sh5_recipe import TRAINING_RECIPE_VERSION, ARCHITECTURE_VERSION, RUNTIME_PROPOSAL
from training_common import (atomic_json, atomic_torch_save, append_jsonl, sha256, set_seed,
    model_checkpoint, validate, worker_seed, now_iso)

START_STEP = 0
CFG={'steps':200000,'start_step':START_STEP,'batch_size':128,'workers':2,'lr':2e-5,'backbone_lr':2e-6,'weight_decay':1e-4,
     'warmup_steps':1000,'min_lr_ratio':.1,'validation_every':2000,'checkpoint_every':2000,
     'periodic_every':10000,'periodic_keep':2,'log_every':20,'early_stopping':False,
     'teacher_start_ratio':0.,'teacher_end_step':0,'posterior_action_fraction':.25,'seed':905943,
     'training_recipe_version':TRAINING_RECIPE_VERSION,'architecture_version':ARCHITECTURE_VERSION,
     'model_config':MODEL_CONFIG,'dataset_root':str(DATA),'split':'unchanged existing train/validation; 156/18 episodes',
     'sampler':'equal task mass, equal episode mass; no activity oversampling',
     'initialization':'scratch policy; ImageNet ResNet18 backbone only; fresh AdamW and RNG seed',
     'parent_checkpoint':None,
     'batch_size_fixed':True,
     'tactile_latent':'always zero prior; never encoded future action',
     'action_latent':'75% zero prior; 25% posterior throughout training; validate always zero prior',
     'loss':dict(kl_weight=10.,tactile_weight=2.,tactile_delta_weight=.25,tactile_contact_weight=.25,
                 tactile_static_weight=.5,tactile_inactive_weight=.5,tactile_consistency_weight=.25,
                 tactile_raw_weight=1.,tactile_persistence_weight=.5,tactile_residual_weight=0.,action_group_weight=.5,
                 bridge_weight=50.,warm_weight=10.,safety_margin_ratio=.75,temporal_loss_end_weight=.5),
     'metric_contact_note':'activity proxy, not labeled physical contact',
     'augmentation_execution':'gpu_vectorized_v1',
     'powered_deployment_approved':False}
def gradient_groups(policy):
    groups=defaultdict(float)
    for n,p in policy.named_parameters():
        if p.grad is None: continue
        if 'backbones' in n: g='vision_backbone'
        elif 'cross_attn_1' in n: g='vision_to_tactile_attention'
        elif 'cross_attn_2' in n: g='tactile_to_vision_attention'
        elif 'transformer.decoder' in n: g='shared_decoder'
        elif 'transformer.encoder' in n: g='shared_encoder'
        elif '.encoder.' in n or 'encoder_action_proj' in n or 'encoder_joint_proj' in n or 'latent_proj.' in n: g='action_posterior_encoder'
        elif 'input_proj_tactile' in n: g='tactile_input_projection'
        elif 'tactile_head' in n: g='tactile_prediction_head'
        elif 'action_head' in n: g='action_prediction_head'
        else: g='other_conditioning'
        groups[g]+=float(p.grad.detach().float().square().sum())
    return {k:math.sqrt(v) for k,v in groups.items()}

def selection_scores(m):
    inactive=[];active_dynamic=[]
    for task,p in m['per_task'].items():
        idle='left_tactile' if task=='0' else 'right_tactile'
        active='right_tactile_contact' if task=='0' else 'left_tactile_contact'
        inactive.append(max(0.,p['tactile_skill_ratios'][idle]-1.))
        active_dynamic.append(p['tactile_skill_ratios'][active])
    tactile=max(m['tactile_skill_ratios']['left_tactile'],m['tactile_skill_ratios']['right_tactile'])+.25*sum(inactive)+.25*sum(active_dynamic)
    overall=m['selection_score']+.1*sum(inactive)
    return {'overall':overall,'tactile':tactile,'action':m['action_l1_norm'],'prior_phase':overall}

def save_contract(policy):
    c={'architecture_version':ARCHITECTURE_VERSION,'model_config':MODEL_CONFIG,'robot_type':'ffw_sh5_rev1',
       'joint_order':JOINTS,'action_units':'radians','action_representation':'absolute joint command targets',
       'action_shape':[100,54],'state_offsets':[-15,-12,-9,-6,-3,0],
       'tactile_history_offsets':list(range(-17,1)),'tactile_future_offsets':list(range(18)),
       'task_id':{'0':'right hand Task905','1':'left hand Task943'},'fps':30,
       'image_key':'observation.images.rgb.cam_left_head','image_input':'uint8 RGB 720x1280; original intended orientation',
       'image_preprocessing':'cv2.INTER_LINEAR ->188x336; /255; ImageNet mean/std; no Molmo dots',
       'tactile_preprocessing':'left45+right45 raw; concatenate delta from oldest row; no baseline subtraction, no /255',
       'persistence':'current raw90 + zero delta90; repeat18; normalize using future stats',
       'normalization_stats_sha256':sha256(RUN/'normalization_stats.pt'),
       'action_decoder':'soft URDF bounds beta1000, inward margin1e-5; inherited 16-row arm warm ramp; normalized inverse',
       'joint_lower':JOINT_LOWER.tolist(),'joint_upper':JOINT_UPPER.tolist(),
       'bridge_caps_rad':BRIDGE_CAPS,'warm_caps_rad':WARM_CAPS,
       'runtime_proposal':RUNTIME_PROPOSAL,'runtime_entrypoint':'source/runtime.py:Runtime',
       'existing_cyclo_loader_compatible':False,'powered_deployment_approved':False,
       'robot_acceptance_pending':['new raw/task loader integration','live sensor age and calibration audit',
          'offline replay with raw-before-postprocessing checks','no-command shadow latency and watchdog',
          'operator-approved low-speed guarded trials; success-rate evaluation']}
    for name,value in [('train_config.json',CFG),('inference_config.json',c)]:
        p=RUN/name
        if p.exists():assert json.loads(p.read_text())==value, f'config changed: {name}'
        else:atomic_json(p,value)
    policy._normalization_sha256=sha256(RUN/'normalization_stats.pt')
    policy._inference_config_sha256=sha256(RUN/'inference_config.json')
    source={str(p.relative_to(ROOT/'source')):sha256(p) for p in sorted((ROOT/'source').rglob('*.py'))}
    p=RUN/'provenance/launch_source_sha256.json'
    if p.exists():assert json.loads(p.read_text())==source,'source changed since launch'
    else:atomic_json(p,source)

@torch.inference_mode()
def ablation(policy,vd,stats,device):
    policy.eval(); results={}
    for task in (0,1):
        indices=np.where(vd.arrays.tasks[vd.anchors]==task)[0]
        indices=indices[np.linspace(0,len(indices)-1,min(256,len(indices)),dtype=int)]
        sums=defaultdict(float); count=0; delta=defaultdict(float)
        for cpu in DataLoader(Subset(vd,indices.tolist()),batch_size=64,shuffle=False):
            b={k:v.to(device) for k,v in cpu.items()}
            with torch.autocast('cuda',dtype=torch.bfloat16):
                base,_=inference_forward(policy,b,stats)
                shuffled=dict(b)
                # Roll within task; persistence and tactile history are swapped together.
                for k in ('tactile_history','tactile_persistence'):shuffled[k]=b[k].roll(1,0)
                swapped,_=inference_forward(policy,shuffled,stats)
                handle=policy.model.tactile_head.register_forward_hook(lambda m,inp,out:torch.zeros_like(out))
                try: no_future,_=inference_forward(policy,b,stats)
                finally: handle.remove()
            lo,hi=(7,14) if task==0 else (0,7)
            hand_lo,hand_hi=(34,54) if task==0 else (14,34)
            idx=list(range(lo,hi))+list(range(hand_lo,hand_hi))
            target=b['action'][...,idx]
            for k,a in [('normal',base),('shuffled_history',swapped),('persistence_future',no_future)]:
                e=(a[...,idx].float()-target).abs();sums[k]+=float(e.sum())
                delta[k]+=float((a[...,idx].float()-base[...,idx].float()).abs().sum())
            count+=target.numel()
        results[str(task)]={k:v/count for k,v in sums.items()}
        results[str(task)]['history_ablation_error_ratio']=sums['shuffled_history']/max(sums['normal'],1e-12)
        results[str(task)]['future_ablation_error_ratio']=sums['persistence_future']/max(sums['normal'],1e-12)
        results[str(task)]['action_change_norm']={k:v/count for k,v in delta.items()}
    return results

def collect_metrics(policy,val_dl,vd,stats,device,step):
    m=validate(policy,val_dl,stats,device,step=step,amp_enabled=True,transition_steps=2000,start_ratio=.5)
    m['ablation']=ablation(policy,vd,stats,device)
    m['per_task']={}
    for task in (0,1):
        ids=np.where(vd.arrays.tasks[vd.anchors]==task)[0].tolist()
        dl=DataLoader(Subset(vd,ids),batch_size=128,shuffle=False,num_workers=0)
        mt=validate(policy,dl,stats,device,step=step,amp_enabled=True,transition_steps=2000,start_ratio=.5)
        m['per_task'][str(task)]={k:mt[k] for k in ('samples','action_l1_norm','tactile_l1_norm','tactile_skill_ratios','activity_counts','release_safety_pass')}
    # The old generic gate is only a numerical screen, never a deployment approval.
    m['offline_numerical_screen_pass']=m.pop('offline_release_pass')
    m['offline_release_pass']=False
    m['robot_deployment_approved']=False
    m['tactile_learning_pass']=(m['tactile_skill_pass'] and all(
        all(v < (.99 if ('right' if task=='0' else 'left') in k else 1.02)
            for k,v in p['tactile_skill_ratios'].items())
        and p['activity_counts']['right_tactile' if task=='0' else 'left_tactile']>0
        for task,p in m['per_task'].items()))
    return m

def weights(td):
    task=td.arrays.tasks[td.anchors];ep=td.arrays.episode_index[td.anchors]
    w=np.ones(len(td),np.float64)
    for t in (0,1):
        episodes=np.unique(ep[task==t])
        for e in episodes:
            mask=(task==t)&(ep==e);w[mask]/=mask.sum()*len(episodes)*2
    return torch.from_numpy(w)


def export_candidate(step,best):
    # Small local reference bundle; no automatic robot upload or deployment.
    out=RUN/'export_candidate';out.mkdir(exist_ok=True)
    for name in ('train_config.json','inference_config.json','normalization_stats.pt','normalization_stats.json'):
        shutil.copy2(RUN/name,out/name)
    shutil.copytree(ROOT/'source',out/'source',dirs_exist_ok=True,ignore=shutil.ignore_patterns(
        '__pycache__','train_task519.py','prepare_task519.py','inference_loader.py','preprocess.py','benchmark_training.py'))
    (out/'checkpoints').mkdir(exist_ok=True)
    target=out/'checkpoints/best_model.pt'
    shutil.copy2(RUN/'checkpoints/best_model.pt',target)
    atomic_json(out/'selection.json',{'last_step':step,'best':best,'robot_deployment_approved':False,
        'note':'Inference candidate; inspect validation and robot integration before use.'})
    atomic_json(out/'SHA256SUMS.json',{str(p.relative_to(out)):sha256(p) for p in out.rglob('*') if p.is_file() and p.name!='SHA256SUMS.json'})

def main():
    ap=argparse.ArgumentParser();ap.add_argument('--resume',action='store_true'); args=ap.parse_args()
    step=0;stop={'signal':None};start=time.monotonic();initial=0;best={};last_improvement=0
    for sig in (signal.SIGINT,signal.SIGTERM):signal.signal(sig,lambda s,f:stop.update(signal=s))
    def status(state,**extra):
        elapsed=time.monotonic()-start;rate=(step-initial)/max(elapsed,1e-6)
        atomic_json(RUN/'status.json',dict(state=state,updated_at=now_iso(),current_step=step,total_steps=CFG['steps'],
            tmux_session='vitac905943_b128_scratch',steps_per_second=rate,eta_hours=(CFG['steps']-step)/rate/3600 if rate else None,
            checkpoint_every=CFG['checkpoint_every'],best=best,**extra))
    try:
        status('initializing');set_seed(CFG['seed']);torch.set_num_threads(2)
        torch.backends.cuda.matmul.allow_tf32=True;torch.backends.cudnn.allow_tf32=True
        for name,h in json.loads((RUN/'provenance/dataset_fingerprint.json').read_text()).items():assert sha256(DATA/name)==h
        td,vd,stats=load_datasets();td.gpu_augmentation=True;device=torch.device('cuda')
        sampler=WeightedRandomSampler(weights(td),len(td),replacement=True)
        train_dl=DataLoader(td,batch_size=CFG['batch_size'],sampler=sampler,num_workers=CFG['workers'],
            pin_memory=True,persistent_workers=True,prefetch_factor=2,worker_init_fn=worker_seed,drop_last=True)
        val_dl=DataLoader(vd,batch_size=128,shuffle=False,num_workers=2,
            pin_memory=True,persistent_workers=True,prefetch_factor=2)
        policy=build_policy(pretrained_backbone=True,lr=CFG['lr'],backbone_lr=CFG['backbone_lr']).to(device)
        torch.nn.init.zeros_(policy.model.tactile_head.weight);torch.nn.init.zeros_(policy.model.tactile_head.bias)
        save_contract(policy);optimizer=optimizer_for(policy,CFG['lr'],CFG['backbone_lr'],CFG['weight_decay'])
        ck=RUN/'checkpoints';latest=ck/'latest.pt'
        if args.resume:
            saved=torch.load(latest,map_location='cpu',weights_only=False)
            assert saved['training_recipe_version']==TRAINING_RECIPE_VERSION
            assert saved['inference_config_sha256']==policy._inference_config_sha256
            assert saved['normalization_stats_sha256']==policy._normalization_sha256
            policy.load_state_dict(saved['model'],strict=True);optimizer.load_state_dict(saved['optimizer'])
            step=saved['global_step'];best=saved['best'];last_improvement=saved['last_improvement']
            random.setstate(saved['rng']['python']);np.random.set_state(saved['rng']['numpy'])
            torch.set_rng_state(saved['rng']['torch']);torch.cuda.set_rng_state_all(saved['rng']['cuda']);del saved
        elif latest.exists():raise RuntimeError('Use --resume for existing run')
        else:
            assert step == 0 and not optimizer.state
            atomic_json(RUN/'provenance/initialization.json',{
                'start_step':0, 'policy_checkpoint_loaded':False, 'optimizer_state_count':len(optimizer.state),
                'pretrained_backbone':'ImageNet ResNet18 only', 'seed':CFG['seed'],
                'parent_checkpoint':None, 'fixed_batch_size':128})
            print('[SCRATCH] fresh policy and optimizer; ImageNet backbone only; batch128 fixed',flush=True)
        initial=step;start=time.monotonic()
        def save_latest():
            atomic_torch_save({**model_checkpoint(policy,step,None,'resume_latest'),'optimizer':optimizer.state_dict(),
                'best':best,'last_improvement':last_improvement,'rng':{'python':random.getstate(),'numpy':np.random.get_state(),
                    'torch':torch.get_rng_state(),'cuda':torch.cuda.get_rng_state_all()},
                'resume_note':'data worker and sampler cursor restart; RNG and optimizer preserved'},latest)
        def evaluate():
            nonlocal last_improvement
            status('validating')
            m=collect_metrics(policy,val_dl,vd,stats,device,step)
            scores=selection_scores(m)
            m['feedback_selection_score']=scores['overall']
            m['feedback_tactile_score']=scores['tactile']
            changed=[]
            for key,score in (scores.items() if step > 0 else []):
                previous=best.get(key,{'score':float('inf')})['score']
                if score<previous-1e-4:
                    best[key]={'score':score,'step':step};changed.append(key)
                    name='best_model.pt' if key=='overall' else f'best_{key}.pt'
                    atomic_torch_save(model_checkpoint(policy,step,m,f'best_{key}'),ck/name)
            if changed:last_improvement=step
            append_jsonl(RUN/'metrics.jsonl',m);atomic_json(RUN/'last_validation.json',m)
            print('[validation]',json.dumps(m),flush=True)
            save_latest();status('training')
        if not args.resume:evaluate()
        it=iter(train_dl);rolling=defaultdict(float);n=0;zeros=0;reason='max_steps'
        bar=tqdm(total=CFG['steps'],initial=step,desc='ViTacFormer scratch batch128 0 -> 200k',unit='step',dynamic_ncols=True)
        while step<CFG['steps']:
            try:cpu=next(it)
            except StopIteration:it=iter(train_dl);cpu=next(it)
            b={k:v.to(device,non_blocking=True) for k,v in cpu.items()}
            b['image']=prepare_images(b['image'],augment=True)
            phase,ratio='predicted_future_tactile',0.;prior=(step-START_STEP)%4!=3
            scale=lr_scale(step-START_STEP,CFG['steps']-START_STEP,1000,.1)
            optimizer.param_groups[0]['lr']=CFG['lr']*scale;optimizer.param_groups[1]['lr']=CFG['backbone_lr']*scale
            policy.train();optimizer.zero_grad(set_to_none=True)
            with torch.autocast('cuda',dtype=torch.bfloat16):
                losses,_,_=training_forward(policy,b,stats=stats,teacher_forcing_ratio=ratio,prior_action=prior,**CFG['loss'])
            if not torch.isfinite(losses['loss']):raise FloatingPointError('nonfinite loss')
            losses['loss'].backward()
            tg=policy.model.tactile_head.weight.grad; touch_grad=float(tg.float().norm()) if tg is not None else 0.
            zeros=zeros+1 if touch_grad==0 else 0
            if zeros>=100:raise RuntimeError('100 consecutive zero tactile head gradients')
            grad=torch.nn.utils.clip_grad_norm_(policy.parameters(),1.)
            if not torch.isfinite(grad):raise FloatingPointError('nonfinite gradient')
            module_grads=gradient_groups(policy) if (step+1)%20==0 else {}
            optimizer.step();step+=1;bar.update()
            for k,v in losses.items():rolling[k]+=float(v.detach())
            rolling['tactile_head_grad_norm']+=touch_grad;rolling['grad_norm']+=float(grad);n+=1
            if step==1 or step%20==0:
                rec=dict(record_type='train',timestamp=now_iso(),step=step,teacher_forcing_ratio=ratio,prior_action=prior,
                    lr=optimizer.param_groups[0]['lr'],module_gradient_norms=module_grads,gpu_peak_gib=torch.cuda.max_memory_allocated()/2**30,
                    **{k:v/n for k,v in rolling.items()})
                append_jsonl(RUN/'metrics.jsonl',rec);status('training');bar.set_postfix(loss=f"{rec['loss']:.4f}",tactile=f"{rec['tactile_l1']:.4f}",gt=f'{ratio:.2f}')
                rolling.clear();n=0
            if stop['signal'] or (step%20==0 and shutil.disk_usage(RUN).free<4*2**30):
                save_latest();status('stopped_by_signal' if stop['signal'] else 'paused_low_disk');bar.close();return
            if step%2000==0 or step==CFG['steps']:
                evaluate()
                # User requested a full run to 200k; do not stop on validation plateaus.
            if step%10000==0:
                atomic_torch_save(model_checkpoint(policy,step,None,'periodic'),ck/f'step_{step:06d}.pt')
                old=sorted(ck.glob('step_*.pt'))
                for p in old[:-2]:p.unlink()
        bar.close();save_latest();export_candidate(step,best)
        atomic_json(RUN/'training_summary.json',dict(completed_at=now_iso(),step=step,reason=reason,best=best,robot_deployment_approved=False))
        status('completed',reason=reason)
    except BaseException as exc:
        status('failed',error=f'{type(exc).__name__}: {exc}');traceback.print_exc();raise

if __name__=='__main__':main()
