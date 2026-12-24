#!/usr/bin/env python3
"""Scratch SH5 ViTacFormer training over the de-duplicated 519+608 corpus."""
from __future__ import annotations

import argparse
import hashlib
import json
import os
import random
import sys
import time
import traceback
from collections import defaultdict
from datetime import datetime, timezone
from pathlib import Path

import numpy as np
import torch
from torch.utils.data import ConcatDataset, DataLoader
from tqdm.auto import tqdm
from sh5_recipe import ACTION_HORIZON, TRAINING_RECIPE_VERSION, TEMPORAL_LOSS_END_WEIGHT, RUNTIME_PROPOSAL
from wandb_logging import RunLogger

from sh5_data import (
    GROUPS, TACTILE_GROUPS, SH5Arrays, SH5WindowDataset, anchors_for,
    build_image_cache, compute_combined_normalization_stats, load_split, to_device,
)
from sh5_model import (
    MODEL_CONFIG, JOINT_LOWER, JOINT_UPPER, BRIDGE_CAPS, WARM_CAPS,
    build_policy, curriculum, inference_forward, lr_scale, optimizer_for,
    training_forward,
)


def now_iso():
    return datetime.now(timezone.utc).astimezone().isoformat()


def sha256(path: Path):
    d=hashlib.sha256()
    with path.open('rb') as f:
        for block in iter(lambda:f.read(4*1024*1024),b''): d.update(block)
    return d.hexdigest()


def atomic_json(path: Path, payload):
    tmp=path.with_name(path.name+f'.tmp.{os.getpid()}')
    tmp.write_text(json.dumps(payload,ensure_ascii=False,indent=2)+'\n',encoding='utf-8')
    os.replace(tmp,path)


def append_jsonl(path: Path, payload):
    with path.open('a',encoding='utf-8') as f:
        f.write(json.dumps(payload,sort_keys=True)+'\n'); f.flush()


def atomic_torch_save(payload,path:Path):
    tmp=path.with_name(path.name+f'.tmp.{os.getpid()}')
    torch.save(payload,tmp); os.replace(tmp,path)


def set_seed(seed):
    random.seed(seed); np.random.seed(seed); torch.manual_seed(seed); torch.cuda.manual_seed_all(seed)


def worker_seed(_):
    seed=torch.initial_seed()%(2**32); np.random.seed(seed); random.seed(seed)


def denormalize(value,mean,std):
    return value.float()*std.to(value.device)+mean.to(value.device)


class Accumulator:
    def __init__(self):
        self.sums=defaultdict(float); self.counts=defaultdict(int); self.maxima=defaultdict(float)
    def add(self,key,value,count):
        self.sums[key]+=float(value); self.counts[key]+=int(count)
    def mean(self,key):
        return self.sums[key]/max(1,self.counts[key])


@torch.inference_mode()
def validate(policy,loader,stats,device,*,step,amp_enabled,transition_steps,start_ratio):
    policy.eval(); acc=Accumulator()
    am,asd=stats['action_mean'].to(device),stats['action_std'].to(device)
    sm,ssd=stats['state_mean'].to(device),stats['state_std'].to(device)
    tm,tsd=stats['tactile_future_mean'].to(device),stats['tactile_future_std'].to(device)
    lower,upper=JOINT_LOWER.to(device),JOINT_UPPER.to(device)
    finite=True
    for cpu in loader:
        batch=to_device(cpu,device)
        with torch.autocast('cuda',dtype=torch.bfloat16,enabled=amp_enabled):
            action_hat,tactile_hat=inference_forward(policy,batch,stats)
        action_hat=action_hat.float(); tactile_hat=tactile_hat.float()
        finite=finite and bool(torch.isfinite(action_hat).all() and torch.isfinite(tactile_hat).all())
        at=batch['action'].float(); tt=batch['tactile_future'].float(); tp=batch['tactile_persistence'].float()
        ae=(action_hat-at).abs(); te=(tactile_hat-tt).abs(); pe=(tp-tt).abs()
        acc.add('action_l1_norm',ae.sum(),ae.numel()); acc.add('tactile_l1_norm',te.sum(),te.numel())
        acc.add('tactile_persistence_l1_norm',pe.sum(),pe.numel())
        ar=denormalize(action_hat,am,asd); atr=denormalize(at,am,asd)
        tr=denormalize(tactile_hat,tm,tsd); ttr=denormalize(tt,tm,tsd); tpr=denormalize(tp,tm,tsd)
        sr=denormalize(batch['state'].float(),sm,ssd)[:,-1]
        are=(ar-atr).abs(); tre=(tr-ttr).abs(); pre=(tpr-ttr).abs()
        for group,(lo,hi) in GROUPS.items():
            for suffix,values in [('norm',ae[...,lo:hi]),('rad',are[...,lo:hi])]:
                acc.add(f'{group}_l1_{suffix}',values.sum(),values.numel())
        for group,indices_np in TACTILE_GROUPS.items():
            indices=torch.as_tensor(indices_np,device=device)
            for suffix,values in [('norm',te.index_select(-1,indices)),('raw',tre.index_select(-1,indices))]:
                acc.add(f'{group}_l1_{suffix}',values.sum(),values.numel())
            pv=pre.index_select(-1,indices)
            acc.add(f'{group}_persistence_l1_raw',pv.sum(),pv.numel())
            contact=batch['tactile_contact_mask'][..., 0 if group=='left_tactile' else 1]
            model_time=tre.index_select(-1,indices).mean(-1); persist_time=pv.mean(-1)
            for condition,mask in [('contact',contact),('noncontact',~contact)]:
                if mask.any():
                    acc.add(f'{group}_{condition}_l1_raw',model_time[mask].sum(),mask.sum())
                    acc.add(f'{group}_persistence_{condition}_l1_raw',persist_time[mask].sum(),mask.sum())
        over=torch.maximum((lower-ar).clamp_min(0),(ar-upper).clamp_min(0))
        acc.sums['urdf_violations']+=int((over>0).sum()); acc.counts['predicted_values']+=ar.numel()
        acc.maxima['urdf_max_overshoot_rad']=max(acc.maxima['urdf_max_overshoot_rad'],float(over.max()))
        adjacent=ar[:,1:]-ar[:,:-1]
        for group,(lo,hi) in GROUPS.items():
            delta=adjacent[...,lo:hi].abs(); key=f'{group}_bridge'
            acc.sums[f'{key}_violations']+=int((delta>BRIDGE_CAPS[group]).sum()); acc.counts[f'{key}_values']+=delta.numel()
            acc.maxima[f'{key}_max_rad']=max(acc.maxima[f'{key}_max_rad'],float(delta.max()))
            gap=(ar[:,0,lo:hi]-sr[:,lo:hi]).abs()
            acc.sums[f'{group}_warm_violations']+=int((gap>WARM_CAPS[group]).sum()); acc.counts[f'{group}_warm_values']+=gap.numel()
            acc.maxima[f'{group}_warm_max_rad']=max(acc.maxima[f'{group}_warm_max_rad'],float(gap.max()))
        align=(ar[:,:9]-sr[:,None]).square().sum(-1).argmin(-1)
        for bi in range(len(ar)):
            aligned=ar[bi,int(align[bi]):int(align[bi])+20]
            if len(aligned)<2: continue
            for group,(lo,hi) in GROUPS.items():
                delta=(aligned[1:,lo:hi]-aligned[:-1,lo:hi]).abs(); key=f'aligned20_{group}'
                acc.sums[f'{key}_violations']+=int((delta>BRIDGE_CAPS[group]).sum()); acc.counts[f'{key}_values']+=delta.numel()
                acc.maxima[f'{key}_max_rad']=max(acc.maxima[f'{key}_max_rad'],float(delta.max()))
    phase,ratio=curriculum(step,transition_steps,start_ratio)
    metrics={'record_type':'validation','timestamp':now_iso(),'step':step,'curriculum_phase':phase,
             'teacher_forcing_ratio':0.0,'validation_path':'predicted_future_tactile_zero_latent_bounded_action',
             'samples':len(loader.dataset),'finite_predictions':finite}
    metric_keys=['action_l1_norm','tactile_l1_norm','tactile_persistence_l1_norm']
    metric_keys += [f'{g}_l1_{s}' for g in GROUPS for s in ('norm','rad')]
    metric_keys += [f'{g}_l1_{s}' for g in TACTILE_GROUPS for s in ('norm','raw')]
    metric_keys += [f'{g}_persistence_l1_raw' for g in TACTILE_GROUPS]
    metric_keys += [f'{g}_{c}_l1_raw' for g in TACTILE_GROUPS for c in ('contact','noncontact')]
    metric_keys += [f'{g}_persistence_{c}_l1_raw' for g in TACTILE_GROUPS for c in ('contact','noncontact')]
    for key in metric_keys: metrics[key]=acc.mean(key)
    total_bridge=total_bridge_values=total_warm=total_warm_values=0
    safety={'urdf_violations':int(acc.sums['urdf_violations']),'predicted_values':acc.counts['predicted_values'],
            'urdf_violation_rate':acc.sums['urdf_violations']/max(1,acc.counts['predicted_values']),
            'urdf_max_overshoot_rad':acc.maxima['urdf_max_overshoot_rad'],'groups':{}}
    for group in GROUPS:
        bv=int(acc.sums[f'{group}_bridge_violations']); bc=acc.counts[f'{group}_bridge_values']
        wv=int(acc.sums[f'{group}_warm_violations']); wc=acc.counts[f'{group}_warm_values']
        total_bridge+=bv; total_bridge_values+=bc; total_warm+=wv; total_warm_values+=wc
        safety['groups'][group]={'bridge_cap_rad':BRIDGE_CAPS[group],'bridge_violations':bv,'bridge_values':bc,
            'bridge_max_rad':acc.maxima[f'{group}_bridge_max_rad'],'warm_cap_rad':WARM_CAPS[group],
            'warm_violations':wv,'warm_values':wc,'warm_max_rad':acc.maxima[f'{group}_warm_max_rad'],
            'aligned20_bridge_violations':int(acc.sums[f'aligned20_{group}_violations']),
            'aligned20_bridge_values':acc.counts[f'aligned20_{group}_values'],
            'aligned20_bridge_max_rad':acc.maxima[f'aligned20_{group}_max_rad']}
    safety['bridge_violation_rate']=total_bridge/max(1,total_bridge_values)
    safety['warm_violation_rate']=total_warm/max(1,total_warm_values); metrics['safety']=safety
    ratios={}
    for g in TACTILE_GROUPS:
        ratios[g]=metrics[f'{g}_l1_raw']/max(1e-12,metrics[f'{g}_persistence_l1_raw'])
        ratios[f'{g}_contact']=metrics[f'{g}_contact_l1_raw']/max(1e-12,metrics[f'{g}_persistence_contact_l1_raw'])
    metrics['tactile_skill_ratios']=ratios
    metrics['activity_mask_definition']='at least 3 taxels change >5 raw units from current reading; not calibrated contact'
    metrics['tactile_skill_pass']=all(v<0.99 for v in ratios.values())
    metrics['contact_metric_note']='legacy contact key names denote the activity proxy, not physical contact'
    metrics['activity_counts']={g:acc.counts[f'{g}_contact_l1_raw'] for g in TACTILE_GROUPS}
    metrics['tactile_skill_pass'] &= all(v>0 for v in metrics['activity_counts'].values())
    metrics['release_safety_pass']=(finite and safety['urdf_violations']==0 and total_bridge==0 and total_warm==0)
    metrics['offline_release_pass']=metrics['release_safety_pass'] and metrics['tactile_skill_pass']
    worst_action=max(metrics[f'{g}_l1_norm'] for g in GROUPS); worst_tactile=max(metrics[f'{g}_l1_norm'] for g in TACTILE_GROUPS)
    skill_penalty=sum(max(0.0,v-1.0) for v in ratios.values())
    metrics['selection_score']=(metrics['action_l1_norm']+metrics['tactile_l1_norm']+0.25*worst_action+0.25*worst_tactile
        +10*safety['urdf_violation_rate']+5*safety['bridge_violation_rate']+5*safety['warm_violation_rate']+skill_penalty)
    return metrics


def model_checkpoint(policy, step, metrics, selection):
    return {
        'format_version': 4,
        'training_recipe_version': TRAINING_RECIPE_VERSION,
        'action_chunk': ACTION_HORIZON,
        'inference_config': '../inference_config.json',
        'normalization_stats': '../normalization_stats.pt',
        'normalization_stats_sha256': getattr(policy, '_normalization_sha256', None),
        'inference_config_sha256': getattr(policy, '_inference_config_sha256', None),
        'model': {k: v.detach().float().cpu() for k, v in policy.state_dict().items()},
        'global_step': step,
        'selection': selection,
        'validation_metrics': metrics,
        'architecture_version': MODEL_CONFIG['architecture_version'],
        'source_repo_commit': MODEL_CONFIG['source_repo_commit'],
        'initialization': 'scratch_policy_with_imagenet_resnet18_backbone_only',
    }


