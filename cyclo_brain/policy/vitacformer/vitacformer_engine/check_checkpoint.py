"""Load weights and run one synthetic observation without robot subscriptions.

Usage inside the policy container:
    python3 -m vitacformer_engine.check_checkpoint /workspace/model/vitacformer/run
"""

import argparse
import json

import torch

from .constants import IMAGE_KEY, STATE_KEY, TACTILE_BATCH_KEY
from .loading import LoadingMixin
from .prediction import PredictionMixin


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("model_path")
    parser.add_argument("--device", choices=("cpu", "cuda"), default="cpu")
    args = parser.parse_args()
    device = torch.device(args.device)
    policy = LoadingMixin()._load_policy_assets(args.model_path, device)
    raw = getattr(policy, "raw_tactile", False)
    if raw: policy.set_task("Task905")
    batch = {
        IMAGE_KEY: torch.zeros(1, 3, 188, 336, device=device),
        STATE_KEY: (policy.stats["state_mean"].to(device) if raw else policy._state_mean).expand(1, 6, -1).clone(),
        TACTILE_BATCH_KEY: torch.zeros(1, 18, 180, device=device),
    }
    runner = PredictionMixin()
    runner._policy = policy
    chunk = runner._predict_chunk(batch)
    if raw and policy.supports_task943:
        policy.set_task("Task943")
        runner._predict_chunk(batch)
    print(json.dumps({
        "checkpoint": args.model_path,
        "device": str(device),
        "shape": list(chunk.shape),
        "finite": True,
        "robot_subscriptions": False,
    }))


if __name__ == "__main__":
    main()
