"""SH5 GuidedVLA release adapter. Imports of model code are worker-local."""
from contextlib import contextmanager
import hashlib
import json
import logging
from pathlib import Path
import sys
from tempfile import TemporaryDirectory

REPOSITORY = "RobotisSW/GR00T-N1.7-SH5-1059-1060-ThreeCam-GuidedVLA-20261213"
REVISION = "ab629d78baf0e6e4ea9fb66710270e3f0d362439"
HASHES = json.loads(Path(__file__).with_name("guidedvla_sha256.json").read_text())


def digest(path):
    # JetPack Python 3.10 lacks hashlib.file_digest.
    sha = hashlib.sha256()
    with open(path, "rb") as stream:
        for block in iter(lambda: stream.read(4 * 1024 * 1024), b""):
            sha.update(block)
    return sha.hexdigest()


def _verify(root, name):
    if digest(root / name) != HASHES[name]:
        raise ValueError(f"GuidedVLA checksum mismatch: {name} (expected {REVISION})")


def bundle_paths(path):
    path = Path(path)
    root = path.parent if path.name.startswith("checkpoint-") and not (path / "config.json").exists() else path
    _verify(root, "retained.json")
    retained = json.loads((root / "retained.json").read_text())
    best = root / f"checkpoint-{retained['best']['step']}"
    selected = best if path == root else path
    if selected not in (best, root / f"checkpoint-{retained['latest']}"):
        raise ValueError(f"Unknown GuidedVLA checkpoint: {selected}")
    _verify(root, selected.name + "/sha256.json")
    return root, selected


@contextmanager
def guided_source(path):
    """Never add a writable model repository or its bytecode to sys.path."""
    if "gr00t" in sys.modules:
        raise RuntimeError("GuidedVLA requires an isolated GR00T worker")
    root, _ = bundle_paths(path)
    with TemporaryDirectory(prefix="guidedvla-") as directory:
        for name, expected in HASHES.items():
            if not name.endswith(".py"):
                continue
            source = (root / name).read_bytes()
            if hashlib.sha256(source).hexdigest() != expected:
                raise ValueError(f"Unrecognized GuidedVLA code: {name} (expected {REVISION})")
            target = Path(directory) / name
            target.parent.mkdir(parents=True, exist_ok=True)
            target.write_bytes(source)
        sys.path.insert(0, directory)
        try:
            yield
        finally:
            sys.path.remove(directory)


class GuidedAdapter:
    def __init__(self, path):
        import gc
        import torch
        from accelerate import init_empty_weights
        from runtime.cached_cosmos_processor import cached_cosmos_processor
        from policy import (COSMOS_REV, EmbodimentTag, Gr00tN1d7, Gr00tN1d7Config,
                            GuidedPolicy, load_vlm_overlay, processing)
        import weights

        root, selected = bundle_paths(path)
        # Release any stale module cycles when changing steps on Jetson.
        gc.collect()
        torch.cuda.empty_cache()
        logging.getLogger("groot_inference").info("Loading GuidedVLA %s", selected)
        for name in HASHES:
            if name.startswith("processor/") or name in ("config.json", "vlm.safetensors", "da3.safetensors"):
                _verify(root, name)
        kwargs = {"local_files_only": True, "revision": COSMOS_REV}
        cfg = Gr00tN1d7Config(**json.loads((root / "config.json").read_text()))
        with cached_cosmos_processor(full_tactile_checkpoint=True):
            self.processor = processing.Gr00tN1d7Processor.from_pretrained(
                root / "processor", local_files_only=True, transformers_loading_kwargs=kwargs
            )
            self.processor.eval()
            # The bundle replaces every backbone and expert parameter. Allocate
            # once on Jetson shared memory and rebuild non-persistent RoPE buffers.
            with init_empty_weights():
                self.model = Gr00tN1d7(cfg, transformers_loading_kwargs=kwargs)
            # from_config inherits the Cosmos BF16 default, whereas the
            # reference loader uses FP32 weights with BF16 autocast.
            self.model.float().to_empty(device="cuda")
            self.model.backbone.model.tie_weights()
            self.model.backbone.restore_tactile_rotary_buffers()
        load_vlm_overlay(self.model.backbone, root / "vlm.safetensors")
        self.guided = GuidedPolicy(self.model, root / "da3.safetensors").cuda().eval()
        weights.digest = digest
        weights.restore(self.guided, selected)
        self.embodiment_tag = EmbodimentTag.NEW_EMBODIMENT
        self.modality_configs = self.processor.get_modality_configs()[self.embodiment_tag.value]
        self.collate_fn = self.processor.collator

    def get_action(self, observation):
        """Match policy.predict, retaining TTG and the Cyclo preview hook."""
        import numpy as np
        import torch
        from policy import CAMERAS, VLAStepData

        states = {key: value[0] for key, value in observation["state"].items()}
        language = self.modality_configs["language"].modality_keys[0]
        step = VLAStepData(
            images={key: [observation["video"][key][0, 0]] for key in CAMERAS},
            states=states, actions={}, text=observation["language"][language][0][0],
            embodiment=self.embodiment_tag,
        )
        with torch.no_grad():
            item = self.processor([{"type": "step", "content": step}])
            rgb = torch.from_numpy(np.stack([np.asarray(im) for im in item["vlm_content"]["images"]]))[None]
            inputs = self.collate_fn([item])["inputs"]
            with torch.autocast("cuda", dtype=torch.bfloat16):
                output = self.guided(inputs, rgb, predict=True)
            joints = self.processor.decode_action(
                output["action_pred"][0].float().cpu().numpy(), self.embodiment_tag, state=states
            )
            ttg = output["ttg_pred"].float().cpu().numpy()
        return {key: value[None] for key, value in joints.items()}, {
            "time_to_goal": ttg, "time_to_goal_unit": "frames",
        }
