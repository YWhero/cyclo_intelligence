"""Load the producer's TargetConditioned ACT and preserve its input contract."""

import hashlib
import importlib.util
import json
from pathlib import Path

import cv2
import numpy as np
import torch


def model_root(model_path):
    selected = Path(model_path)
    start = selected.parent if selected.is_file() else selected
    for root in (start, *list(start.parents)[:3]):
        if (root / "target_conditioned.json").is_file():
            return root
    return None


def source_module(path, name):
    spec = importlib.util.spec_from_file_location(name, path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class TargetConditionedPolicy:
    def __init__(self, model_path, device):
        root = model_root(model_path)
        if root is None:
            raise ValueError("TargetConditioned model metadata is missing")
        self.root = root
        recipe = json.loads((root / "target_conditioned.json").read_text())
        self.source = root / recipe["source"]
        self.io = json.loads((self.source / "io_spec.json").read_text())
        if self.io["task"] != "000905":
            raise ValueError("This adapter currently supports Task000905 only")
        selected = Path(model_path)
        checkpoint = selected if selected.is_file() else root / recipe["checkpoint"]
        receipt = json.loads(Path(str(checkpoint) + ".json").read_text())
        with checkpoint.open("rb") as stream:
            digest = hashlib.file_digest(stream, "sha256").hexdigest()
        if checkpoint.stat().st_size != receipt["bytes"] or digest != receipt["sha256"]:
            raise ValueError("ACT checkpoint SHA-256 mismatch")
        saved = torch.load(checkpoint, map_location="cpu", weights_only=True, mmap=True)
        manifest_hash = hashlib.sha256((self.source / "data/manifest.json").read_bytes()).hexdigest()
        if saved["schema"] != 1 or saved["manifest"] != manifest_hash:
            raise ValueError("ACT preprocessing manifest does not match checkpoint")
        if saved["step"] != receipt["step"] or saved["features"] != json.loads(
            (self.source / "data/features.json").read_text()
        )["names"]:
            raise ValueError("ACT step or joint feature order mismatch")
        if saved["spec"] != {"mode": "dual", "chunk": 50, "execute": 5}:
            raise ValueError("Unsupported TargetConditioned ACT execution specification")
        producer = source_module(self.source / "policy.py", "tc_act_producer_policy")
        self.conditioning = source_module(self.source / "conditioning.py", "tc_act_conditioning")
        self.net = producer.Policy(saved["spec"], saved["stats"], pretrained=False)
        self.net.load_state_dict(saved["weights"], strict=True)
        self.device = torch.device(device)
        self.net.to(self.device).eval()
        self.features = saved["features"]
        self.step = saved["step"]
        self.lock = self.conditioning.TargetLock()
        self.action_keys = ["arm_right", "hand_right"]
        self.action_names = ([f"arm_r_joint{i}" for i in range(1, 8)]
                             + [f"finger_r_joint{i}" for i in range(1, 21)])
        self.action_indices = [self.features["action"].index(n) for n in self.action_names]
        self._cuda_graph = None
        self._graph_inputs = None
        self._graph_result = None
        self._host_inputs = None

    def reset(self):
        self.lock.reset()

    @torch.inference_mode()
    def predict(self, batch):
        required = {
            "head": (1, 3, 360, 640), "wrist": (1, 3, 480, 360),
            "mask": (1, 360, 640), "geo": (1, 6), "state": (1, 60),
        }
        tensors = {}
        for key, shape in required.items():
            # Validate live NumPy inputs before upload; checking each field
            # on CUDA would synchronize the camera/control thread repeatedly.
            tensor = torch.as_tensor(batch[key], device="cpu")
            if tuple(tensor.shape) != shape or (
                    tensor.is_floating_point() and not torch.isfinite(tensor).all()):
                raise ValueError(f"Invalid ACT {key}: expected finite {shape}")
            tensors[key] = tensor
        for key in ("head", "wrist"):
            if tensors[key].dtype != torch.uint8:
                raise ValueError("ACT RGB inputs must use uint8")
        if not torch.all((tensors["mask"] == 0) | (tensors["mask"] == 1)):
            raise ValueError("ACT target mask must be binary")
        # Source TargetLock returns bool masks; the saved example uses uint8.
        # Canonical dtypes preserve both accepted inputs in the fixed graph.
        tensors["mask"] = tensors["mask"].to(dtype=torch.uint8)
        tensors["geo"] = tensors["geo"].to(dtype=torch.float32)
        tensors["state"] = tensors["state"].to(dtype=torch.float32)
        with torch.autocast(self.device.type, dtype=torch.bfloat16,
                            enabled=self.device.type == "cuda", cache_enabled=False):
            if self.device.type == "cuda":
                if self._cuda_graph is None:
                    self._host_inputs = {key: torch.empty_like(value, pin_memory=True)
                                         for key, value in tensors.items()}
                    self._graph_inputs = {key: value.to(self.device)
                                          for key, value in tensors.items()}
                    stream = torch.cuda.Stream()
                    stream.wait_stream(torch.cuda.current_stream())
                    # Upstream ACT constructs its zero latent on the CPU and
                    # then copies it to CUDA. Allocate that same constant on
                    # CUDA so the deterministic forward can be captured.
                    with torch.cuda.stream(stream), torch.device(self.device):
                        for _ in range(3):
                            self.net.commands(self._graph_inputs)
                    torch.cuda.current_stream().wait_stream(stream)
                    self._cuda_graph = torch.cuda.CUDAGraph()
                    with torch.cuda.graph(self._cuda_graph), torch.device(self.device):
                        self._graph_result = self.net.commands(self._graph_inputs)
                for key, value in tensors.items():
                    if value.dtype != self._graph_inputs[key].dtype:
                        raise ValueError(f"ACT {key} dtype changed after CUDA warm-up")
                    self._host_inputs[key].copy_(value)
                    self._graph_inputs[key].copy_(self._host_inputs[key], non_blocking=True)
                self._cuda_graph.replay()
                result = self._graph_result.clone()
            else:
                result = self.net.commands(tensors)
        if tuple(result.shape) != (1, 50, 60) or not torch.isfinite(result).all():
            raise ValueError("ACT must return finite physical commands of shape (1,50,60)")
        return result

    def next_action(self, head_rgb, wrist_rgb, state, mask, identity, capture_ns, now_ns):
        # The source contract checks visibility on every 30 Hz tick, including
        # ticks that reuse one of the five queued predictions.
        try:
            age = now_ns - capture_ns
            if capture_ns <= 0 or age < 0 or age > 150_000_000:
                raise ValueError("ACT head capture is stale or has an invalid clock")
            if mask.shape != head_rgb.shape[:2]:
                raise ValueError("ACT target mask must be registered to the head image")
            if self.lock.identity is None:
                self.lock.begin(identity)
            resized = cv2.resize(mask.astype(np.uint8), (640, 360), interpolation=cv2.INTER_NEAREST)
            resized, geo, allowed = self.lock.update(identity, capture_ns, resized)
            if not allowed or not geo[4]:
                self.lock.queue.clear()
                return None
            if not self.lock.queue:
                batch = {
                    "head": self.conditioning.rgb_input(head_rgb, True)[None],
                    "wrist": self.conditioning.rgb_input(wrist_rgb, False)[None],
                    "mask": resized[None], "geo": geo[None],
                    "state": np.asarray(state, dtype=np.float32)[None],
                }
                commands = self.predict(batch)[0, :self.net.spec["execute"]].cpu().numpy()
                self.lock.queue.extend(commands)
            full = self.lock.queue.popleft()
            return full[self.action_indices].astype(np.float64)
        except Exception:
            self.lock.queue.clear()
            raise
