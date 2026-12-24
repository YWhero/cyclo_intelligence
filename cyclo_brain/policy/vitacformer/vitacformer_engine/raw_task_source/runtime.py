"""Reference offline SH5 runtime; raw tactile and explicit task ID are mandatory."""
from pathlib import Path
import json
import cv2
import numpy as np
import torch
from sh5_data import IMAGE_MEAN, IMAGE_STD
from sh5_model import build_policy, inference_forward
from training_common import sha256

def preprocess(state_history, tactile_history, image_rgb, task_id, stats):
    state=np.asarray(state_history,dtype=np.float32)
    raw=np.asarray(tactile_history,dtype=np.float32)
    image=np.asarray(image_rgb)
    if state.shape!=(6,54) or raw.shape!=(18,90) or image.shape!=(720,1280,3):
        raise ValueError('Need state [6,54], raw tactile [18,90], uint8 RGB [720,1280,3]')
    if task_id not in (0,1) or image.dtype!=np.uint8 or not np.isfinite(state).all() or not np.isfinite(raw).all():
        raise ValueError('Invalid task or observations')
    representation=np.concatenate([raw,raw-raw[:1]],-1)
    persistence=np.concatenate([raw[-1],np.zeros(90,np.float32)])
    im=torch.from_numpy(cv2.resize(image,(336,188),interpolation=cv2.INTER_LINEAR).copy()).permute(2,0,1).float()/255
    return {'state':((torch.from_numpy(state)-stats['state_mean'])/stats['state_std'])[None],
            'image':((im-IMAGE_MEAN)/IMAGE_STD)[None],
            'tactile_history':((torch.from_numpy(representation)-stats['tactile_history_mean'])/stats['tactile_history_std'])[None],
            'tactile_persistence':((torch.from_numpy(persistence)-stats['tactile_future_mean'])/stats['tactile_future_std'])[None,None].expand(1,18,180),
            'task_onehot':torch.nn.functional.one_hot(torch.tensor([task_id]),2).float()}

class Runtime:
    def __init__(self,root,checkpoint='checkpoints/best_model.pt',device='cpu'):
        root=Path(root); self.device=torch.device(device)
        self.contract=json.loads((root/'inference_config.json').read_text())
        self.stats=torch.load(root/'normalization_stats.pt',weights_only=True)
        saved=torch.load(root/checkpoint,map_location='cpu',weights_only=False)
        assert saved['normalization_stats_sha256']==sha256(root/'normalization_stats.pt')
        assert saved['inference_config_sha256']==sha256(root/'inference_config.json')
        assert saved['architecture_version']==self.contract['architecture_version']
        self.policy=build_policy(pretrained_backbone=False).to(self.device).eval()
        self.policy.load_state_dict(saved['model'],strict=True)
    @torch.inference_mode()
    def predict(self,state_history,tactile_history,image_rgb,task_id):
        b=preprocess(state_history,tactile_history,image_rgb,task_id,self.stats)
        b={k:v.to(self.device) for k,v in b.items()}
        with torch.autocast(self.device.type,dtype=torch.bfloat16,enabled=self.device.type=='cuda'):
            a,t=inference_forward(self.policy,b,self.stats)
        a=a.float().cpu()*self.stats['action_std']+self.stats['action_mean']
        t=t.float().cpu()*self.stats['tactile_future_std']+self.stats['tactile_future_mean']
        if not torch.isfinite(a).all() or not torch.isfinite(t).all():raise ValueError('Nonfinite model output')
        return a[0].numpy(),t[0].numpy()
