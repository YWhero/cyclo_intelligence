"""Task905/943 raw-tactile artifact adapter; source frozen from supplied bundle."""
import hashlib
import json
import sys
from pathlib import Path

import torch
from .constants import STATE_KEY, IMAGE_KEY, TACTILE_BATCH_KEY

ARCHITECTURE = 'vitacformer_sh5_905943_raw_task_h100_v1'

RIGHT_ONLY_ARCHITECTURE = 'vitacformer_sh5_905_raw_task_h100_v2'

class RawTaskPolicy(torch.nn.Module):
    raw_tactile = True
    supports_task943 = True

    def __init__(self, root, checkpoint, device, architecture):
        super().__init__()
        source = Path(__file__).parent / 'raw_task_source'
        sys.path.insert(0, str(source))
        from sh5_model import build_policy, inference_forward
        self.forward_model = inference_forward
        self.stats = torch.load(root / 'normalization_stats.pt', map_location='cpu', weights_only=True)
        saved = torch.load(checkpoint, map_location='cpu', weights_only=True)
        for name in ('normalization_stats', 'inference_config'):
            path = root / (name + ('.pt' if name == 'normalization_stats' else '.json'))
            if hashlib.sha256(path.read_bytes()).hexdigest() != saved[name + '_sha256']:
                raise ValueError(f'{name} checksum mismatch')
        if saved['architecture_version'] != architecture:
            raise ValueError('Unsupported raw/task architecture')
        self.supports_task943 = architecture != RIGHT_ONLY_ARCHITECTURE
        self.policy = build_policy(pretrained_backbone=False)
        self.policy.load_state_dict(saved['model'], strict=True)
        self.to(device).eval()
        self.task_id = None

    def reset(self):
        self.task_id = None

    def set_task(self, instruction):
        choices = {'0': 0, 'task905': 0, 'task_000905': 0, '1': 1, 'task943': 1, 'task_000943': 1}
        key = str(instruction).strip().lower()
        if key not in choices:
            raise ValueError('Set instruction explicitly to Task905 (right hand) or Task943 (left hand)')
        if choices[key] == 1 and not self.supports_task943:
            raise ValueError('This right-hand checkpoint supports Task905 only')
        self.task_id = choices[key]

    def predict_action_chunk(self, batch):
        if self.task_id is None:
            raise ValueError('Task905 or Task943 instruction is required')
        state, tactile, image = batch[STATE_KEY], batch[TACTILE_BATCH_KEY], batch[IMAGE_KEY]
        stats = {k: v.to(state.device) for k,v in self.stats.items() if torch.is_tensor(v)}
        persistence = torch.cat((tactile[:, -1, :90], torch.zeros_like(tactile[:, -1, :90])), -1)
        mean = image.new_tensor([.485,.456,.406])[None,:,None,None]
        std = image.new_tensor([.229,.224,.225])[None,:,None,None]
        b = {'state': (state-stats['state_mean'])/stats['state_std'],
             'image': (image-mean)/std,
             'tactile_history': (tactile-stats['tactile_history_mean'])/stats['tactile_history_std'],
             'tactile_persistence': ((persistence-stats['tactile_future_mean'])/stats['tactile_future_std'])[:,None].expand(-1,18,-1),
             'task_onehot': torch.nn.functional.one_hot(torch.tensor([self.task_id],device=state.device),2).float()}
        action, _ = self.forward_model(self.policy,b,stats)
        return action.float()*stats['action_std']+stats['action_mean']

def load_raw_task_policy(model_path, device):
    selected = Path(model_path)
    start = selected.parent if selected.is_file() else selected
    for root in (start, *list(start.parents)[:3]):
        config = root/'inference_config.json'
        if not config.is_file():
            continue
        architecture = json.loads(config.read_text()).get('architecture_version')
        if architecture not in (ARCHITECTURE, RIGHT_ONLY_ARCHITECTURE):
            return None
        checkpoint = selected if selected.is_file() else selected/'model.pt'
        if architecture == RIGHT_ONLY_ARCHITECTURE:
            if selected in (root, root / 'checkpoints'):
                checkpoint = root / json.loads((root / 'final.json').read_text())['model_path']
            elif not checkpoint.is_file():
                raise FileNotFoundError(checkpoint)
        elif not checkpoint.is_file():
            checkpoint = root / 'checkpoints/best_model.pt'
        return RawTaskPolicy(root, checkpoint, device, architecture)
    return None
