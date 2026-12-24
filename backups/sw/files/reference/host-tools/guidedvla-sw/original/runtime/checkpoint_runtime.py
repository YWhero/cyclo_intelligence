"""Choose the N1.7 implementation before importing any GR00T model classes."""
import json
from pathlib import Path
import sys

STANDARD_SOURCE = Path(__file__).resolve().parent / "standard_n17"
FEATURES = {
    "use_tactile": "action_head.tactile_encoder.",
    "use_ttg": "action_head.ttg_token",
    "use_latent_mode": "action_head.mode_encoder.",
}


def resolve_directory(path):
    directory = Path(path)
    if directory.is_dir():
        return str(directory.resolve())
    if directory.is_absolute() or str(path).startswith(".") or len(directory.parts) != 2:
        raise FileNotFoundError(f"GR00T checkpoint directory not found: {path}")
    from huggingface_hub import snapshot_download
    return snapshot_download(str(path), allow_patterns=[
        "config.json", "model.safetensors*", "model-*.safetensors", "processor/*",
        "processor_config.json", "statistics.json", "embodiment_id.json",
        "inference_config.json", "dit_model_bf16.trt*",
    ])


def checkpoint_runtime(path):
    directory = Path(path)
    config = json.loads((directory / "config.json").read_text())
    if config.get("model_type") != "Gr00tN1d7":
        raise ValueError(f"Unsupported GR00T model_type: {config.get('model_type')!r}")
    file = directory / "processor_config.json"
    if not file.is_file():
        file = directory / "processor" / file.name
    processor = json.loads(file.read_text()).get("processor_kwargs", {})
    if processor.get("molmo_overlay_bundle") or config.get("molmo_overlay_id"):
        raise ValueError("This checkpoint requires a Molmo overlay runtime")
    index = directory / "model.safetensors.index.json"
    weights = json.loads(index.read_text())["weight_map"] if index.is_file() else None
    for key, prefix in FEATURES.items():
        flag = config.get(key, False)
        if type(flag) is not bool:
            raise ValueError(f"Invalid model flag {key}: {flag!r}")
        if weights is not None and any(name.startswith(prefix) for name in weights) != flag:
            raise ValueError(f"Model configuration and weight index disagree on {key}")
        if key in processor and processor[key] is not flag:
            raise ValueError(f"Model and processor disagree on {key}")
    return "extended" if any(config.get(key) for key in FEATURES) else "standard"


def select_source(runtime):
    if runtime == "standard":
        if not (STANDARD_SOURCE / "gr00t/policy/gr00t_policy.py").is_file():
            raise RuntimeError("Missing pinned standard_n17 submodule")
        if "gr00t" in sys.modules:
            raise RuntimeError("Select the standard runtime before importing gr00t")
        sys.path.insert(0, str(STANDARD_SOURCE))
