"""Cyclo's right-hand tactile FastWAM policy, selected by checkpoint contract."""
import logging
from pathlib import Path

import numpy as np
import torch
from engine import InferenceEngine
from lerobot.configs.policies import PreTrainedConfig
from lerobot.policies.factory import make_pre_post_processors
from lerobot.policies.fastwam import processor_fastwam  # register stored processor steps

from .sh5_fastwam_io import GROUPS, IMAGE, Sh5FastwamClient, load_contract
from .sh5_fastwam_model import Sh5FastwamPolicy, prompt_context

logger = logging.getLogger(__name__)


class Sh5FastwamEngine(InferenceEngine):
    def __init__(self):
        self.robot = self.policy = self.pre = self.post = self.context = None

    @property
    def is_ready(self):
        return self.policy is not None and self.robot is not None

    def load_policy(self, request):
        try:
            root = Path(request.model_path)
            if not (root / "config.json").is_file() and (root / "pretrained_model").is_dir():
                root = root / "pretrained_model"
            contract = load_contract(root)
            if request.robot_type != "ffw_sh5_rev1":
                raise ValueError("SH5 FastWAM requires ffw_sh5_rev1")
            self.instruction = contract["instruction"]
            if request.task_instruction and request.task_instruction.strip() != self.instruction:
                raise ValueError(f"Task905 requires the instruction: {self.instruction}")
            if getattr(request, "acceleration_mode", "") not in ("", "pytorch"):
                raise ValueError("SH5 FastWAM requires PyTorch")
            self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
            cfg = PreTrainedConfig.from_pretrained(str(root))
            cfg.device = "cpu"
            self.context = prompt_context(cfg, self.instruction, self.device)
            self.policy = Sh5FastwamPolicy(cfg, root).eval().to(self.device)
            self.policy.model.device = self.device
            cfg.device = str(self.device)
            self.pre, self.post = make_pre_post_processors(
                cfg, str(root), preprocessor_overrides={"device_processor": {"device": str(self.device)}})
            self.robot = Sh5FastwamClient(request.robot_type)
            return {"success": True, "message": "Task905 SH5 tactile FastWAM loaded", "action_keys": list(GROUPS)}
        except Exception as exc:
            logger.exception("SH5 FastWAM LOAD failed")
            self.cleanup()
            return {"success": False, "message": str(exc)}

    @torch.inference_mode()
    def get_action_chunk(self, request):
        try:
            if request.task_instruction and request.task_instruction.strip() != self.instruction:
                raise ValueError("Task905 instruction differs from the loaded context")
            rgb, state = self.robot.observation()
            if state.shape != (72,) or not np.isfinite(state).all():
                raise ValueError("Expected 72 finite measured SH5 state channels")
            obs = {IMAGE: torch.from_numpy(rgb).permute(2, 0, 1).float().div_(255),
                   "observation.state": torch.from_numpy(state)}
            batch = self.pre(obs)
            batch.pop("task", None)
            batch.update(self.context)
            with torch.autocast(self.device.type, dtype=torch.bfloat16):
                action = self.post(self.policy.predict_action_chunk(batch))
            if action.shape != (1, 16, 27) or not torch.isfinite(action).all():
                raise ValueError("Expected a finite 16 x 27 SH5 action chunk")
            return {"success": True, "action_chunk": action.detach().cpu().double().numpy().ravel(),
                    "chunk_size": 16, "action_dim": 27}
        except Exception as exc:
            logger.warning("SH5 FastWAM prediction failed: %s", exc)
            return {"success": False, "message": str(exc)}

    def reset_policy(self):
        if self.policy is not None:
            self.policy.reset()

    def cleanup(self):
        if self.robot is not None:
            self.robot.close()
        self.robot = self.policy = self.pre = self.post = self.context = None
        if torch.cuda.is_available():
            torch.cuda.empty_cache()
