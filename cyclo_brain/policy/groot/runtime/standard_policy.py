"""Load a full Cosmos-based N1.7 checkpoint using the selected upstream policy."""
from contextlib import ExitStack
import torch

from gr00t.data.embodiment_tags import EmbodimentTag
from gr00t.policy import gr00t_policy
from runtime.cached_cosmos_processor import cached_cosmos_processor


def _restore_rotary_buffers(model):
    # HF meta initialization can leave these non-persistent buffers empty.
    # Use the installed Transformers implementation to derive them from config.
    qwen = model.backbone.model
    visual = qwen.visual.rotary_pos_emb
    language = qwen.language_model.rotary_emb
    config = qwen.config.vision_config
    with torch.device("cpu"):
        vision_freq = type(visual)(config.hidden_size // config.num_heads // 2).inv_freq
        language_freq = type(language)(config=qwen.language_model.config).inv_freq
    visual.register_buffer("inv_freq", vision_freq, persistent=False)
    language.register_buffer("inv_freq", language_freq, persistent=False)
    if hasattr(language, "original_inv_freq"):
        language.original_inv_freq = language_freq


def load_full_policy(model_path):
    original = gr00t_policy.AutoModel

    class FullModel:
        @staticmethod
        def from_pretrained(path, **kwargs):
            wants_info = kwargs.pop("output_loading_info", False)
            model, info = original.from_pretrained(path, output_loading_info=True, **kwargs)
            errors = {k: info[k] for k in ("missing_keys", "unexpected_keys", "mismatched_keys", "error_msgs")
                      if info.get(k)}
            if errors:
                raise ValueError(f"Incomplete or incompatible N1.7 checkpoint: {errors}")
            _restore_rotary_buffers(model)
            return (model, info) if wants_info else model

    with ExitStack() as stack:
        stack.enter_context(cached_cosmos_processor(True))
        gr00t_policy.AutoModel = FullModel
        stack.callback(setattr, gr00t_policy, "AutoModel", original)
        return gr00t_policy.Gr00tPolicy(embodiment_tag=EmbodimentTag.NEW_EMBODIMENT,
                                       model_path=model_path, device="cuda")
