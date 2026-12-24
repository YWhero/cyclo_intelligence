"""Live VLM prompt-to-image attention for the GR00T N1.7 inference engines."""
import base64
from contextlib import ExitStack
import json
from pathlib import Path
import time

import cv2
import numpy as np

PREVIEW = Path("/workspace/.groot-preview/vlm16.json")
REQUESTED_LAYER = 16


def clear_preview(logger):
    try:
        PREVIEW.unlink(missing_ok=True)
    except OSError:
        logger.warning("Could not clear previous GR00T attention preview", exc_info=True)


def image_attention(module, hidden, embeddings, ids, valid, image_id):
    from transformers.models.qwen3_vl.modeling_qwen3_vl import apply_rotary_pos_emb, repeat_kv

    valid = valid.bool()
    keys = ((ids == image_id) & valid).nonzero().flatten()
    query = valid.nonzero().flatten()[-1:]
    if not keys.numel() or not query.numel() or keys[-1] >= query[0]:
        raise ValueError("Expected image keys before the last prompt query")
    shape = (*hidden.shape[:-1], -1, module.head_dim)
    q = module.q_norm(module.q_proj(hidden).view(shape)).transpose(1, 2)
    k = module.k_norm(module.k_proj(hidden).view(shape)).transpose(1, 2)
    q, k = apply_rotary_pos_emb(q, k, *embeddings)
    k = repeat_kv(k, module.num_key_value_groups)
    scores = (q[:, :, query].float() * k[:, :, keys].float()).sum(-1)
    return (scores * module.scaling).softmax(-1).mean(dim=1)[0]


def encode_views(frames, camera_keys, grids, merge, row):
    if not frames or len(frames) != len(grids) or not camera_keys or len(frames) % len(camera_keys):
        raise ValueError("Camera images and VLM grids do not match")
    if not np.isfinite(row).all() or not np.isclose(row.sum(), 1, atol=1e-4):
        raise ValueError("Invalid attention probabilities")
    if any(t != 1 or h <= 0 or w <= 0 or h % merge or w % merge for t, h, w in grids):
        raise ValueError("Unsupported VLM image grid")
    shapes = [(h // merge, w // merge) for _, h, w in grids]
    if sum(h * w for h, w in shapes) != row.size:
        raise ValueError("VLM image grid and token count differ")

    # Both processors flatten in time-major, camera-minor order. Display the
    # latest frame of each view. Use the same attention scale across cameras.
    start = len(frames) - len(camera_keys)
    offset = sum(h * w for h, w in shapes[:start])
    views = []
    for camera, frame, (h, w) in zip(camera_keys, frames[start:], shapes[start:]):
        grid = row[offset:offset + h * w].reshape(h, w)
        offset += h * w
        rgb = np.asarray(frame)
        height, width = rgb.shape[:2]
        density = np.clip(grid * row.size / 4, 0, 1)
        heat = cv2.applyColorMap((255 * cv2.resize(density, (width, height))).astype(np.uint8), cv2.COLORMAP_TURBO)
        overlay = cv2.addWeighted(cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR), .5, heat, .5, 0)
        ok, jpg = cv2.imencode(".jpg", overlay)
        if not ok:
            raise ValueError("JPEG encoder failed")
        views.append({"camera": camera, "jpeg": base64.b64encode(jpg).decode("ascii")})
    return views


def predict_with_preview(policy, observation, logger, destination=PREVIEW):
    frames = inputs = row = None
    layer_number = None

    def collate(features):
        nonlocal frames, inputs
        batch = original(features)
        if len(features) == 1:
            frames = features[0].get("vlm_content", {}).get("images")
            inputs = batch.get("inputs")
        return batch

    def capture(module, args, kwargs):
        nonlocal row
        try:
            hidden = args[0] if args else kwargs["hidden_states"]
            ids = inputs["input_ids"][0].to(hidden.device)
            valid = inputs["attention_mask"][0].to(hidden.device)
            row = image_attention(module, hidden, kwargs["position_embeddings"], ids, valid,
                                  model.config.image_token_id).detach()
        except Exception:
            logger.exception("Could not extract GR00T VLM layer %s attention", layer_number)

    with ExitStack() as stack:
        try:
            model = policy.model.backbone.model
            layers = model.language_model.layers
            layer_number = min(REQUESTED_LAYER, len(layers))
            handle = layers[layer_number - 1].self_attn.register_forward_pre_hook(capture, with_kwargs=True)
            stack.callback(handle.remove)
            original = policy.collate_fn
            policy.collate_fn = collate
            stack.callback(setattr, policy, "collate_fn", original)
        except Exception:
            logger.exception("Could not attach GR00T VLM preview")
        result = policy.get_action(observation)

    payload = {"layer": layer_number, "message": "Attention unavailable for this inference frame"}
    if row is not None and frames:
        try:
            views = encode_views(frames, policy.modality_configs["video"].modality_keys,
                                 inputs["image_grid_thw"].tolist(), model.config.vision_config.spatial_merge_size,
                                 row.float().cpu().numpy())
            # Keep the single-camera payload compatible with existing clients.
            payload = {"layer": layer_number, **(views[0] if len(views) == 1 else {"views": views})}
        except Exception:
            logger.exception("Could not render GR00T VLM preview")
    try:
        payload["frame_id"] = str(time.time_ns())
        destination.parent.mkdir(parents=True, exist_ok=True)
        temporary = destination.with_suffix(".tmp")
        temporary.write_text(json.dumps(payload))
        temporary.replace(destination)
    except OSError:
        logger.exception("Could not publish GR00T VLM preview")
    return result
