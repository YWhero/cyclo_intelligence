"""Deployment-oriented SH5 ViTacFormer construction and loss helpers."""

from __future__ import annotations

import math
import sys
from pathlib import Path

import torch
from torch.nn import functional as F

SOURCE_ROOT = Path(__file__).resolve().parent
for path in (SOURCE_ROOT, SOURCE_ROOT / "detr"):
    if str(path) not in sys.path:
        sys.path.insert(0, str(path))

from policy import ACTPolicy  # noqa: E402
from sh5_recipe import ACTION_HORIZON, ARCHITECTURE_VERSION, TEMPORAL_LOSS_END_WEIGHT

MODEL_CONFIG = {
    "architecture": "ViTacFormer cross-attention + future tactile prediction + bounded SH5 decoder",
    "architecture_version": ARCHITECTURE_VERSION,
    "source_repo_commit": "d94788272b5f5e18a80bf62e3e5d51e7d2581d77",
    "state_dim": 54,
    "state_history": 6,
    "task_condition": {"0": "right hand Task905", "1": "left hand Task943"},
    "qpos_input_dim": 326,
    "tactile_semantics": "raw90 plus within-window delta90; no baseline subtraction",
    "tactile_dim": 180,
    "tactile_history": 18,
    "action_dim": 54,
    "action_chunk": ACTION_HORIZON,
    "camera_names": ["observation.images.rgb.cam_left_head"],
    "hidden_dim": 512,
    "dim_feedforward": 3200,
    "enc_layers": 4,
    "dec_layers": 7,
    "nheads": 8,
    "backbone": "resnet18",
    "action_bound_beta": 1000.0,
}

JOINT_LOWER = torch.tensor(
    [-3.14, 0.0, -3.14, -2.9361, -3.14, -1.57, -1.8201]
    + [-3.14, -3.14, -3.14, -2.9361, -3.14, -1.57, -1.5804]
    + [-1.57, 0.0, -1.57, -1.57] + [-0.6, 0.0, 0.0, 0.0] * 4
    + [-1.57, -3.14, 0.0, 0.0] + [-0.6, 0.0, 0.0, 0.0] * 4,
    dtype=torch.float32,
)
JOINT_UPPER = torch.tensor(
    [3.14, 3.14, 3.14, 1.0786, 3.14, 1.57, 1.5804]
    + [3.14, 0.0, 3.14, 1.0786, 3.14, 1.57, 1.8201]
    + [1.57, 3.14, 0.0, 0.0] + [0.6, 2.0, 1.57, 1.57] * 4
    + [1.57, 0.0, 1.57, 1.57] + [0.6, 2.0, 1.57, 1.57] * 4,
    dtype=torch.float32,
)
GROUPS = {
    "left_arm": (0, 7), "right_arm": (7, 14),
    "left_hand": (14, 34), "right_hand": (34, 54),
}
BRIDGE_CAPS = {g: 0.03 for g in GROUPS}
WARM_CAPS = {"left_arm": 0.55, "right_arm": 0.61, "left_hand": 1.55, "right_hand": 0.70}
TACTILE_SIDE_INDICES = {
    "left": torch.cat((torch.arange(0, 45), torch.arange(90, 135))),
    "right": torch.cat((torch.arange(45, 90), torch.arange(135, 180))),
}


def policy_args(*, pretrained_backbone: bool, lr: float = 1e-4,
                backbone_lr: float = 1e-5, weight_decay: float = 1e-4) -> dict:
    return {
        "lr": lr, "lr_backbone": backbone_lr, "weight_decay": weight_decay,
        "num_queries": MODEL_CONFIG["action_chunk"], "kl_weight": 10.0,
        "hidden_dim": MODEL_CONFIG["hidden_dim"],
        "dim_feedforward": MODEL_CONFIG["dim_feedforward"],
        "backbone": MODEL_CONFIG["backbone"], "enc_layers": MODEL_CONFIG["enc_layers"],
        "dec_layers": MODEL_CONFIG["dec_layers"], "nheads": MODEL_CONFIG["nheads"],
        "camera_names": MODEL_CONFIG["camera_names"], "use_tactile": True,
        "pretrained_backbone": pretrained_backbone,
    }


def build_policy(*, pretrained_backbone: bool, lr: float = 1e-4,
                 backbone_lr: float = 1e-5,
                 weight_decay: float = 1e-4) -> ACTPolicy:
    return ACTPolicy(policy_args(
        pretrained_backbone=pretrained_backbone, lr=lr,
        backbone_lr=backbone_lr, weight_decay=weight_decay,
    ))


def kl_divergence(mu: torch.Tensor, logvar: torch.Tensor) -> torch.Tensor:
    """Compute KL in FP32; BF16 cancellation produced negative KL in v1."""
    mu32, logvar32 = mu.float(), logvar.float()
    return (-0.5 * (1.0 + logvar32 - mu32.square() - logvar32.exp())).sum(1).mean().clamp_min(0.0)


def _action_stats(stats: dict[str, torch.Tensor], device: torch.device):
    mean = torch.as_tensor(stats["action_mean"], device=device, dtype=torch.float32)
    std = torch.as_tensor(stats["action_std"], device=device, dtype=torch.float32)
    return mean, std


def bound_action(action_logits: torch.Tensor, stats: dict[str, torch.Tensor], *, beta: float = 1000.0):
    """Smoothly map decoded raw radians inside every SH5 URDF interval."""
    mean, std = _action_stats(stats, action_logits.device)
    numerical_margin = 1e-5
    lower = JOINT_LOWER.to(action_logits.device) + numerical_margin
    upper = JOINT_UPPER.to(action_logits.device) - numerical_margin
    raw = action_logits.float() * std + mean
    bounded = lower + F.softplus(raw - lower, beta=beta) - F.softplus(raw - upper, beta=beta)
    # Preserve the inward numerical margin through normalization round trips.
    bounded = torch.maximum(lower, torch.minimum(upper, bounded))
    return (bounded - mean) / std, bounded


def apply_warm_start_ramp(action_raw: torch.Tensor, batch: dict[str, torch.Tensor],
                          stats: dict[str, torch.Tensor], rows: int = 16):
    """Start arm chunks at current safe state and reach model output over 16 rows."""
    state_mean = torch.as_tensor(stats["state_mean"], device=action_raw.device, dtype=torch.float32)
    state_std = torch.as_tensor(stats["state_std"], device=action_raw.device, dtype=torch.float32)
    current = batch["state"].float()[:, -1] * state_std + state_mean
    margin = 1e-5
    lower = JOINT_LOWER.to(action_raw.device) + margin
    upper = JOINT_UPPER.to(action_raw.device) - margin
    safe_current = torch.maximum(lower, torch.minimum(upper, current))
    count = min(rows, action_raw.shape[1])
    alpha = torch.linspace(0.0, 1.0, count, device=action_raw.device, dtype=torch.float32)[None, :, None]
    # SH5 follower hand state is not the same command-space representation as
    # the 40-D hand action. Ramp only the two 7-D arms; preserve hand outputs.
    target_arms = action_raw[:, count - 1:count, :14]
    ramp_arms = safe_current[:, None, :14] * (1.0 - alpha) + target_arms * alpha
    ramp = torch.cat((ramp_arms, action_raw[:, :count, 14:]), dim=-1)
    return torch.cat((ramp, action_raw[:, count:]), dim=1)


def normalize_action_raw(action_raw: torch.Tensor, stats: dict[str, torch.Tensor]):
    mean, std = _action_stats(stats, action_raw.device)
    return (action_raw - mean) / std


def _tactile_objective(tactile_hat, batch, *, stats, delta_weight, contact_weight,
                       persistence_weight, residual_weight, static_weight,
                       inactive_weight, consistency_weight, raw_weight):
    target = batch["tactile_future"].float()
    pred = tactile_hat.float()
    persistence = batch["tactile_persistence"].float()
    absolute = (pred-target).abs()
    baseline_error = (persistence-target).abs()
    side_errors = torch.stack([absolute.index_select(-1, ids.to(pred.device)).mean(-1)
                              for ids in TACTILE_SIDE_INDICES.values()],-1)
    base_side = torch.stack([baseline_error.index_select(-1, ids.to(pred.device)).mean(-1)
                            for ids in TACTILE_SIDE_INDICES.values()],-1)
    activity = batch["tactile_contact_mask"]
    def masked_mean(values, mask):
        return (values*mask).sum()/mask.sum().clamp_min(1)
    tactile_l1 = absolute.mean()
    dynamic_l1 = masked_mean(side_errors,activity)
    static_l1 = masked_mean(side_errors,~activity)
    # Task0 uses right hand: the inactive side is left (index0), and vice versa.
    inactive = torch.nn.functional.one_hot(batch['task_id'],2).bool()[:,None,:].expand_as(activity)
    inactive_l1 = masked_mean(side_errors,inactive)
    excess = (side_errors-base_side).clamp_min(0).mean()
    delta_l1 = F.l1_loss(pred[:,1:]-pred[:,:-1], target[:,1:]-target[:,:-1])
    residual_l1 = (pred-persistence).abs().mean()
    mean=torch.as_tensor(stats['tactile_future_mean'],device=pred.device)
    std=torch.as_tensor(stats['tactile_future_std'],device=pred.device)
    raw=pred*std+mean
    current=(persistence*std+mean)[:,0,:90]
    # Both output halves are learned, but must describe the same physical forecast.
    consistency=((raw[...,90:]-(raw[...,:90]-current[:,None]))/std[90:].clamp_min(1.)).abs().mean()
    # Match the raw-unit validation objective as well as per-channel normalized L1.
    raw_error=absolute*std
    raw_terms=[]
    for ids in TACTILE_SIDE_INDICES.values():
        ids=ids.to(pred.device)
        raw_terms.append(raw_error.index_select(-1,ids).mean()/std.index_select(0,ids).mean().clamp_min(1.))
    raw_l1=torch.stack(raw_terms).mean()
    objective=(tactile_l1+delta_weight*delta_l1+contact_weight*dynamic_l1+
               static_weight*static_l1+inactive_weight*inactive_l1+
               persistence_weight*excess+residual_weight*residual_l1+
               consistency_weight*consistency+raw_weight*raw_l1)
    return (objective,tactile_l1,delta_l1,dynamic_l1,excess,residual_l1,
            {'tactile_static_l1':static_l1,'tactile_inactive_l1':inactive_l1,
             'tactile_consistency_l1':consistency,'tactile_raw_scaled_l1':raw_l1})


def _trajectory_penalties(action_raw: torch.Tensor, batch: dict[str, torch.Tensor],
                          stats: dict[str, torch.Tensor], margin_ratio: float):
    state_mean = torch.as_tensor(stats["state_mean"], device=action_raw.device, dtype=torch.float32)
    state_std = torch.as_tensor(stats["state_std"], device=action_raw.device, dtype=torch.float32)
    state_raw = batch["state"].float()[:, -1] * state_std + state_mean
    adjacent = (action_raw[:, 1:] - action_raw[:, :-1]).abs()
    bridge_terms, warm_terms = [], []
    for group, (lo, hi) in GROUPS.items():
        bridge_peak = adjacent[..., lo:hi].flatten(1).amax(1)
        warm_peak = (action_raw[:, 0, lo:hi] - state_raw[:, lo:hi]).abs().amax(1)
        bridge_terms.append((bridge_peak - BRIDGE_CAPS[group] * margin_ratio).clamp_min(0.0).mean())
        warm_terms.append((warm_peak - WARM_CAPS[group] * margin_ratio).clamp_min(0.0).mean())
    return torch.stack(bridge_terms).mean(), torch.stack(warm_terms).mean()


def training_forward(
    policy: ACTPolicy,
    batch: dict[str, torch.Tensor],
    *,
    stats: dict[str, torch.Tensor],
    teacher_forcing_ratio: float,
    prior_action: bool = False,
    kl_weight: float = 10.0,
    tactile_weight: float = 1.0,
    tactile_delta_weight: float = 0.5,
    tactile_contact_weight: float = 0.5,
    tactile_persistence_weight: float = 0.0,
    tactile_residual_weight: float = 0.0,
    tactile_static_weight: float = 0.5,
    tactile_inactive_weight: float = 0.5,
    tactile_consistency_weight: float = 0.25,
    tactile_raw_weight: float = 1.0,
    action_group_weight: float = 0.5,
    bridge_weight: float = 20.0,
    warm_weight: float = 10.0,
    safety_margin_ratio: float = 0.75,
    temporal_loss_end_weight: float = TEMPORAL_LOSS_END_WEIGHT,
) -> tuple[dict[str, torch.Tensor], torch.Tensor, torch.Tensor]:
    actions = batch["action"]
    is_pad = torch.zeros(actions.shape[:2], dtype=torch.bool, device=actions.device)
    action_logits, _, (mu, logvar), tactile_hat = policy.model(
        torch.cat((batch["state"].flatten(1), batch["task_onehot"]), 1), batch["image"].unsqueeze(1), None,
        batch["tactile_history"].flatten(1), None if prior_action else actions, None if prior_action else is_pad,
        batch["tactile_future"], tactile_persistence=batch["tactile_persistence"],
        use_gt_tactile=float(teacher_forcing_ratio),
    )
    _, action_raw = bound_action(action_logits, stats)
    action_raw = apply_warm_start_ramp(action_raw, batch, stats)
    action_hat = normalize_action_raw(action_raw, stats)
    action_error = (action_hat - actions.float()).abs()
    action_l1 = action_error.mean()
    if not 0.0 < temporal_loss_end_weight <= 1.0:
        raise ValueError('temporal_loss_end_weight must be in (0, 1]')
    tw = torch.linspace(1.0, temporal_loss_end_weight, actions.shape[1], device=actions.device)
    weighted_error = action_error * (tw / tw.mean())[None, :, None]
    action_temporal_l1 = weighted_error.mean()
    action_group_l1 = torch.stack([
        weighted_error[..., lo:hi].mean() for lo, hi in GROUPS.values()
    ]).mean()
    action_objective = action_temporal_l1 + action_group_weight * action_group_l1
    tactile = _tactile_objective(
        tactile_hat, batch, stats=stats, delta_weight=tactile_delta_weight,
        static_weight=tactile_static_weight, inactive_weight=tactile_inactive_weight,
        consistency_weight=tactile_consistency_weight, raw_weight=tactile_raw_weight,
        contact_weight=tactile_contact_weight,
        persistence_weight=tactile_persistence_weight,
        residual_weight=tactile_residual_weight,
    )
    tactile_objective, tactile_l1, tactile_delta_l1, tactile_contact_l1, persistence_excess, tactile_residual_l1, tactile_extra = tactile
    kl = action_l1.new_zeros(()) if mu is None else kl_divergence(mu, logvar)
    bridge_penalty, warm_penalty = _trajectory_penalties(
        action_raw, batch, stats, safety_margin_ratio,
    )
    total = (
        action_objective + kl_weight * kl + tactile_weight * tactile_objective
        + bridge_weight * bridge_penalty + warm_weight * warm_penalty
    )
    losses = {
        "loss": total, "action_l1": action_l1, "action_temporal_l1": action_temporal_l1,
        "action_group_l1": action_group_l1, "action_objective": action_objective,
        "kl": kl,
        "tactile_l1": tactile_l1, "tactile_objective": tactile_objective,
        "tactile_delta_l1": tactile_delta_l1,
        "tactile_contact_l1": tactile_contact_l1,
        "tactile_persistence_excess": persistence_excess,
        "tactile_residual_l1": tactile_residual_l1,
        "bridge_penalty": bridge_penalty, "warm_penalty": warm_penalty,
    }
    losses.update(tactile_extra)
    return losses, action_hat, tactile_hat


def inference_forward(policy: ACTPolicy, batch: dict[str, torch.Tensor],
                      stats: dict[str, torch.Tensor]) -> tuple[torch.Tensor, torch.Tensor]:
    """Predicted-tactile, zero-latent path with the bounded SH5 action decoder."""
    action_logits, _, latent, tactile_hat = policy.model(
        torch.cat((batch["state"].flatten(1), batch["task_onehot"]), 1), batch["image"].unsqueeze(1), None,
        batch["tactile_history"].flatten(1), actions=None, is_pad=None,
        tactile_next=None, tactile_persistence=batch["tactile_persistence"],
        use_gt_tactile=False,
    )
    if latent != [None, None]:
        raise RuntimeError("Validation/inference did not use the zero latent prior")
    _, action_raw = bound_action(action_logits, stats)
    action_raw = apply_warm_start_ramp(action_raw, batch, stats)
    action_hat = normalize_action_raw(action_raw, stats)
    return action_hat, tactile_hat


def curriculum(step: int, transition_steps: int = 300_000,
               start_ratio: float = 1.0) -> tuple[str, float]:
    if step < 0 or transition_steps <= 0 or not 0.0 <= start_ratio <= 1.0:
        raise ValueError("invalid curriculum arguments")
    if step >= transition_steps:
        return "predicted_future_tactile", 0.0
    return "anneal_teacher_tactile", float(start_ratio) * (1.0 - step / transition_steps)


def optimizer_for(policy: ACTPolicy, lr: float, backbone_lr: float,
                  weight_decay: float) -> torch.optim.Optimizer:
    main, backbone = [], []
    for name, parameter in policy.named_parameters():
        if parameter.requires_grad:
            (backbone if "backbone" in name else main).append(parameter)
    return torch.optim.AdamW(
        [{"params": main, "lr": lr}, {"params": backbone, "lr": backbone_lr}],
        lr=lr, weight_decay=weight_decay,
    )


def lr_scale(step: int, total_steps: int, warmup_steps: int,
             min_lr_ratio: float) -> float:
    if step < warmup_steps:
        return float(step + 1) / float(max(1, warmup_steps))
    progress = min(1.0, (step - warmup_steps) / max(1, total_steps - warmup_steps))
    return min_lr_ratio + (1.0 - min_lr_ratio) * 0.5 * (1.0 + math.cos(math.pi * progress))
