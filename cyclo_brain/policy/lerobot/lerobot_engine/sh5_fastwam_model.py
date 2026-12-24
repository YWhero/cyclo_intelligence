"""Restore a Task905 action predictor without co-resident UMT5 and policy weights."""
import importlib.util
from pathlib import Path
import sys

from accelerate import init_empty_weights
from diffusers import AutoencoderKLWan
from lerobot.policies.fastwam.modeling_fastwam import FastWAMPolicy
from lerobot.policies.fastwam.wan import ActionDiT, FastWAM, MoT, WanVideoDiT, WanVideoVAE38
from safetensors import safe_open
import torch

RUNTIME = Path("/root/.cache/huggingface/sh5-fastwam")


def vae_class():
    import inspect
    if "is_residual" in inspect.signature(AutoencoderKLWan.__init__).parameters:
        return AutoencoderKLWan
    # The Jetson image predates the residual Wan 2.2 VAE. Import the pinned
    # upstream implementation privately so other LeRobot policies keep their version.
    name = "diffusers.models.autoencoders.sh5_wan_0352"
    if name not in sys.modules:
        spec = importlib.util.spec_from_file_location(name, Path(__file__).with_name("wan_vae_0352.py"))
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        sys.modules[name] = module
    return sys.modules[name].AutoencoderKLWan


class Sh5FastwamPolicy(FastWAMPolicy):
    def __init__(self, config, root):
        self.checkpoint_dir = root
        super().__init__(config)

    def _build_core_model(self, cfg):
        # Allocate only structure on meta. Non-parameter RoPE tables stay real.
        with init_empty_weights(include_buffers=False):
            video = WanVideoDiT(**cfg.video_dit_config)
            action = ActionDiT(**cfg.action_dit_config)
            mot = MoT(mixtures={"video": video, "action": action},
                      mot_checkpoint_mixed_attn=cfg.mot_checkpoint_mixed_attn)
        with safe_open(self.checkpoint_dir / "model.safetensors", framework="pt") as weights:
            prefix = "model.mot."
            proprio_keys = {"model.proprio_encoder.bias", "model.proprio_encoder.weight"}
            expected = {prefix + k for k in mot.state_dict()} | proprio_keys
            if set(weights.keys()) != expected:
                raise ValueError("Incomplete or incompatible SH5 FastWAM checkpoint")
            mot.load_state_dict({k: weights.get_tensor(prefix + k) for k in mot.state_dict()},
                                strict=True, assign=True)
            proprio = {k.split(".")[-1]: weights.get_tensor(k) for k in proprio_keys}

        dtype = torch.bfloat16
        vae, info = vae_class().from_pretrained(str(RUNTIME / "vae"), torch_dtype=dtype,
                                                local_files_only=True, output_loading_info=True)
        if any(info.get(k) for k in ("missing_keys", "unexpected_keys", "mismatched_keys", "error_msgs")):
            raise ValueError(f"Wan VAE weights differ from its architecture: {info}")
        scheduling = {f"{kind}_{key}": value for kind in ("video", "action")
                      for key, value in getattr(cfg, f"{kind}_scheduler").items()}
        model = FastWAM(video_expert=video, action_expert=action, mot=mot,
                        vae=WanVideoVAE38(dtype=dtype, device="cpu", pretrained=vae),
                        text_dim=cfg.video_dit_config["text_dim"], proprio_dim=cfg.proprio_dim,
                        torch_dtype=dtype, device="cpu", **scheduling,
                        loss_lambda_video=cfg.loss["lambda_video"], loss_lambda_action=cfg.loss["lambda_action"])
        model.proprio_encoder.load_state_dict(proprio, strict=True, assign=True)
        return model


def prompt_context(cfg, instruction, device):
    # Generated once with the training tokenizer and encoder. Bind the embedding
    # to its exact formatted instruction to prevent silently accepting different text.
    with safe_open(RUNTIME / "task905-context.safetensors", framework="pt") as weights:
        if weights.metadata()["prompt"] != cfg.prompt_template.format(task=instruction):
            raise ValueError("Cached FastWAM context belongs to a different instruction")
        context = weights.get_tensor("context")
        mask = weights.get_tensor("context_mask")
    if (context.shape != (1, cfg.tokenizer_max_len, cfg.video_dit_config["text_dim"])
            or context.dtype != torch.bfloat16 or not torch.isfinite(context).all()
            or mask.shape != context.shape[:2] or mask.dtype != torch.bool or not mask.all()):
        raise ValueError("Invalid Task905 context")
    return {"context": context.to(device), "context_mask": mask.to(device)}
