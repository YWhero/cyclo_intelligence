"""Cyclo InferenceEngine adapter for the supplied Task000905 ACT bundle."""

import logging
import numpy as np
import torch

from engine import InferenceEngine
from .target_conditioned import TargetConditionedPolicy
from .target_conditioned_client import TargetConditionedClient


logger = logging.getLogger(__name__)


class TargetConditionedEngine(InferenceEngine):
    def __init__(self):
        self.policy = None
        self.robot = None
        self.attempt_id = None
        self.previous_threads = None

    @property
    def is_ready(self):
        return self.policy is not None and self.robot is not None

    def load_policy(self, request):
        try:
            if request.robot_type != "ffw_sh5_rev1":
                raise ValueError("TargetConditioned ACT requires ffw_sh5_rev1")
            if (getattr(request, "acceleration_mode", "pytorch") or "pytorch") != "pytorch":
                raise ValueError("TargetConditioned ACT currently uses PyTorch inference")
            self.cleanup()
            device = "cuda" if torch.cuda.is_available() else "cpu"
            self.previous_threads = torch.get_num_threads()
            torch.set_num_threads(3)
            self.policy = TargetConditionedPolicy(request.model_path, device)
            if device == "cuda":
                # Finish CUDA initialization before a live target is armed.
                # These producer example predictions never enter the queue.
                with np.load(self.policy.source / "example/input.npz") as example:
                    batch = {key: example[key][None] for key in example.files}
                for _ in range(2):
                    self.policy.predict(batch)
            self.robot = TargetConditionedClient(request.robot_type)
            for key in self.policy.action_keys:
                actual = self.robot._action_groups[key]["joint_names"]
                expected = ([f"arm_r_joint{i}" for i in range(1, 8)] if key == "arm_right"
                            else [f"finger_r_joint{i}" for i in range(1, 21)])
                if actual != expected:
                    raise ValueError(f"Robot {key} command order differs from the ACT contract")
            return {"success": True, "message": f"TargetConditioned ACT step {self.policy.step} loaded",
                    "action_keys": self.policy.action_keys}
        except Exception as error:
            logger.exception("TargetConditioned ACT load failed")
            self.cleanup()
            return {"success": False, "message": str(error)}

    def get_action_chunk(self, request):
        if not self.is_ready:
            return {"success": False, "message": "TargetConditioned ACT is not loaded"}
        try:
            attempt = self.robot.attempt_id
            if attempt is not None and attempt != self.attempt_id:
                self.policy.reset()
                self.attempt_id = attempt
            action = self.policy.next_action(*self.robot.observation(self.policy))
            if action is None:
                return {"success": False, "message": "Target is occluded or its track has expired"}
            return {"success": True, "action_chunk": np.asarray(action, dtype=np.float64),
                    "chunk_size": 1, "action_dim": 27}
        except Exception as error:
            self.policy.lock.queue.clear()
            return {"success": False, "message": str(error)}

    def reset_policy(self):
        if self.policy is not None:
            self.policy.reset()

    def cleanup(self):
        if self.robot is not None:
            self.robot.close()
        self.robot = None
        self.policy = None
        self.attempt_id = None
        if self.previous_threads is not None:
            torch.set_num_threads(self.previous_threads)
            self.previous_threads = None
