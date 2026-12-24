import json
from pathlib import Path
import pickle
import torch
from detectron2.config import get_cfg
from detectron2.projects.deeplab import add_deeplab_config
from detectron2.modeling import build_model
from detectron2.checkpoint import DetectionCheckpointer
from dafusion.config import add_dafusion_config

root = Path('/workspace/DA-Fusion')
path = root / 'data/checkpoints/mask2former/dafusion_swinL_dualinit.pkl'
with path.open('rb') as file:
    checkpoint = pickle.load(file)['model']
cfg = get_cfg()
add_deeplab_config(cfg)
add_dafusion_config(cfg)
cfg.merge_from_file(str(root / 'dafusion/configs/dafusion_rgbd_uoais_stage1.yaml'))
cfg.MODEL.DEVICE = 'cpu'
cfg.MODEL.WEIGHTS = str(path)
model = build_model(cfg)
state = model.state_dict()
incompatible = [key for key, value in checkpoint.items() if key in state and tuple(value.shape) != tuple(state[key].shape)]
assert set(incompatible) <= {'criterion.empty_weight'}, incompatible
DetectionCheckpointer(model).load(str(path))
for branch in ('swin_rgb', 'swin_d'):
    key = f'backbone.{branch}.patch_embed.proj.weight'
    torch.testing.assert_close(model.state_dict()[key], torch.from_numpy(checkpoint[key]))
new_keys = sorted(set(state) - set(checkpoint))
summary = {'checkpoint': str(path), 'parameters': sum(p.numel() for p in model.parameters()),
           'checkpoint_tensors': len(checkpoint), 'shape_mismatches': incompatible,
           'new_model_tensors_requiring_training': len(new_keys),
           'both_swin_branches_loaded': True}
Path('/workspace/dafusion-init-verification.json').write_text(json.dumps(summary, indent=2))
print(json.dumps(summary, indent=2))
