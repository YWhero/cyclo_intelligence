"""LeRobot v3 adapter for deploy-safe SH5 ViTacFormer datasets."""

from __future__ import annotations

import json
import os
from dataclasses import dataclass
from pathlib import Path
from typing import Iterable

import cv2
import numpy as np
import pyarrow as pa
import pyarrow.parquet as pq
import torch
from torch.nn import functional as F
from torch.utils.data import Dataset


STATE_OFFSETS = np.asarray([-15, -12, -9, -6, -3, 0], dtype=np.int64)
TACTILE_HISTORY_OFFSETS = np.arange(-17, 1, dtype=np.int64)
TACTILE_FUTURE_OFFSETS = np.arange(0, 18, dtype=np.int64)
from sh5_recipe import ACTION_HORIZON
ACTION_OFFSETS = np.arange(0, ACTION_HORIZON, dtype=np.int64)
IMAGE_MEAN = torch.tensor([0.485, 0.456, 0.406], dtype=torch.float32)[:, None, None]
IMAGE_STD = torch.tensor([0.229, 0.224, 0.225], dtype=torch.float32)[:, None, None]
GROUPS = {
    "left_arm": (0, 7),
    "right_arm": (7, 14),
    "left_hand": (14, 34),
    "right_hand": (34, 54),
}
TACTILE_GROUPS = {
    "left_tactile": np.r_[0:45, 90:135],
    "right_tactile": np.r_[45:90, 135:180],
}


def _fixed_list_matrix(table, key: str, width: int) -> np.ndarray:
    column = table[key].combine_chunks()
    values = column.values.to_numpy(zero_copy_only=False)
    result = np.asarray(values, dtype=np.float32).reshape(len(column), width)
    if result.shape != (len(column), width) or not np.isfinite(result).all():
        raise ValueError(f"invalid {key}: shape={result.shape}, finite={np.isfinite(result).all()}")
    return result


@dataclass
class SH5Arrays:
    root: Path
    state: np.ndarray
    action: np.ndarray
    tactile_raw: np.ndarray
    tactile_baseline: np.ndarray
    episode_index: np.ndarray
    frame_index: np.ndarray
    episode_ranges: dict[int, tuple[int, int]]
    video_files: list[Path]
    video_frame_counts: list[int]

    @classmethod
    def load(cls, root: Path | str) -> "SH5Arrays":
        root = Path(root).resolve()
        info_path = root / "meta" / "info.json"
        if not info_path.is_file():
            info_path = root / "info.json"
        info = json.loads(info_path.read_text(encoding="utf-8"))
        expected_rows = int(info["total_frames"])
        expected_episodes = int(info["total_episodes"])
        data_files = sorted(root.glob("data/chunk-*/file-*.parquet"))
        if not data_files:
            raise FileNotFoundError(f"no data parquet below {root}")
        table = pa.concat_tables([pq.read_table(path) for path in data_files])
        state = _fixed_list_matrix(table, "observation.state", 54)
        action = _fixed_list_matrix(table, "action", 54)
        left = _fixed_list_matrix(table, "observation.tactile.left", 45)
        right = _fixed_list_matrix(table, "observation.tactile.right", 45)
        base_left = _fixed_list_matrix(table, "observation.tactile_baseline.left", 45)
        base_right = _fixed_list_matrix(table, "observation.tactile_baseline.right", 45)
        tactile_raw = np.concatenate([left, right], axis=1)
        tactile_baseline = np.concatenate([base_left, base_right], axis=1)
        episode_index = np.asarray(table["episode_index"].combine_chunks().to_numpy(), dtype=np.int64)
        frame_index = np.asarray(table["frame_index"].combine_chunks().to_numpy(), dtype=np.int64)
        if len(state) != expected_rows:
            raise ValueError(f"expected {expected_rows} rows, got {len(state)}")
        episode_ranges: dict[int, tuple[int, int]] = {}
        start = 0
        while start < len(episode_index):
            episode = int(episode_index[start])
            end = start + 1
            while end < len(episode_index) and episode_index[end] == episode:
                end += 1
            if not np.array_equal(frame_index[start:end], np.arange(end - start)):
                raise ValueError(f"episode {episode} frame_index is not contiguous")
            episode_ranges[episode] = (start, end)
            start = end
        if sorted(episode_ranges) != list(range(expected_episodes)):
            raise ValueError(
                f"episodes are not exactly 0..{expected_episodes - 1}"
            )
        video_files = sorted(root.glob(
            "videos/observation.images.rgb.cam_left_head/chunk-*/*.mp4"
        ))
        video_frame_counts = []
        meta_rows = pa.concat_tables([pq.read_table(p) for p in sorted((root / 'meta/episodes').rglob('*.parquet'))]).to_pylist()
        meta_rows.sort(key=lambda x: int(x['episode_index']))
        if len(video_files) != expected_episodes or len(meta_rows) != expected_episodes:
            raise ValueError('Expected one finalized video and metadata row per episode')
        for episode, (path, row) in enumerate(zip(video_files, meta_rows, strict=True)):
            start, end = episode_ranges[episode]
            if int(row['episode_index']) != episode or int(row['length']) != end - start:
                raise ValueError('Metadata/Parquet episode mismatch')
            expected_path = root / info['video_path'].format(video_key='observation.images.rgb.cam_left_head', chunk_index=int(row['videos/observation.images.rgb.cam_left_head/chunk_index']), file_index=int(row['videos/observation.images.rgb.cam_left_head/file_index']))
            if path != expected_path or row['dataset_from_index'] != start or row['dataset_to_index'] != end:
                raise ValueError('Video ordering or global episode boundaries differ')
            cap = cv2.VideoCapture(str(path))
            header = (int(cap.get(cv2.CAP_PROP_FRAME_COUNT)), cap.get(cv2.CAP_PROP_FPS), int(cap.get(cv2.CAP_PROP_FRAME_WIDTH)), int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT)))
            opened = cap.isOpened(); cap.release()
            if not opened or header != (end - start, 30.0, 672, 376):
                raise ValueError(f'Video header does not match training contract: {path} {header}')
            video_frame_counts.append(end - start)
        if sum(video_frame_counts) != len(state):
            raise ValueError(
                f"video frames {sum(video_frame_counts)} != data rows {len(state)}"
            )
        return cls(
            root=root,
            state=state,
            action=action,
            tactile_raw=tactile_raw,
            tactile_baseline=tactile_baseline,
            episode_index=episode_index,
            frame_index=frame_index,
            episode_ranges=episode_ranges,
            video_files=video_files,
            video_frame_counts=video_frame_counts,
        )

    def pressure(self, indices: np.ndarray) -> np.ndarray:
        return np.maximum(
            self.tactile_raw[indices] - self.tactile_baseline[indices], 0.0
        ).astype(np.float32, copy=False)

    def tactile_representation(self, indices: np.ndarray) -> np.ndarray:
        pressure = self.pressure(indices)
        relative = pressure - pressure[..., 0:1, :]
        return np.concatenate([pressure, relative], axis=-1).astype(np.float32, copy=False)


def anchors_for(arrays: SH5Arrays, episodes: Iterable[int]) -> np.ndarray:
    pieces = []
    for episode in episodes:
        start, end = arrays.episode_ranges[int(episode)]
        # All action and observation rows stay inside this episode; no padding.
        pieces.append(np.arange(start + 17, end - (ACTION_HORIZON - 1), dtype=np.int64))
    return np.concatenate(pieces) if pieces else np.empty(0, dtype=np.int64)


def load_split(root: Path | str) -> tuple[list[int], list[int]]:
    payload = json.loads(
        (Path(root) / "_handoff" / "split_seed519.json").read_text(encoding="utf-8")
    )
    train = [int(x) for x in payload["train_episodes"]]
    val = [int(x) for x in payload["validation_episodes"]]
    expected_total = int(payload["total_episodes"])
    expected_train = int(payload["train_count"])
    expected_val = int(payload["validation_count"])
    if (
        len(train) != expected_train
        or len(val) != expected_val
        or set(train) & set(val)
        or set(train) | set(val) != set(range(expected_total))
    ):
        raise ValueError("invalid fixed episode split")
    return train, val


def build_image_cache(arrays: SH5Arrays, cache_path: Path | str) -> dict:
    cache_path = Path(cache_path)
    meta_path = cache_path.with_suffix(cache_path.suffix + ".json")
    expected_size = len(arrays.state) * 188 * 336 * 3
    signature = {
        "shape": [len(arrays.state), 188, 336, 3],
        "dtype": "uint8",
        "source": [
            {"path": str(p), "size": p.stat().st_size, "mtime_ns": p.stat().st_mtime_ns, "frames": n}
            for p, n in zip(arrays.video_files, arrays.video_frame_counts, strict=True)
        ],
        "resize": "cv2.INTER_LINEAR 1280x720 RGB -> 336x188 RGB",
    }
    if cache_path.is_file() and meta_path.is_file() and cache_path.stat().st_size == expected_size:
        if json.loads(meta_path.read_text(encoding="utf-8")) == signature:
            return signature
    cache_path.parent.mkdir(parents=True, exist_ok=True)
    temporary = cache_path.with_name(cache_path.name + f".tmp.{os.getpid()}")
    mm = np.memmap(temporary, dtype=np.uint8, mode="w+", shape=tuple(signature["shape"]))
    global_index = 0
    for video_index, (path, expected) in enumerate(zip(arrays.video_files, arrays.video_frame_counts, strict=True)):
        capture = cv2.VideoCapture(str(path))
        if not capture.isOpened():
            raise RuntimeError(f"cannot open video: {path}")
        count = 0
        while True:
            ok, bgr = capture.read()
            if not ok:
                break
            if count >= expected:
                raise RuntimeError(f"video has more frames than sidecar: {path}")
            rgb = cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB)
            mm[global_index] = cv2.resize(rgb, (336, 188), interpolation=cv2.INTER_LINEAR)
            global_index += 1
            count += 1
        capture.release()
        if video_index % 10 == 0:
            print(f"[image-cache] {video_index + 1}/{len(arrays.video_files)} videos", flush=True)
        if count != expected:
            raise RuntimeError(f"{path}: decoded {count}, expected {expected}")
    if global_index != len(arrays.state):
        raise RuntimeError(f"decoded {global_index}, expected {len(arrays.state)}")
    mm.flush()
    del mm
    os.replace(temporary, cache_path)
    meta_tmp = meta_path.with_name(meta_path.name + f".tmp.{os.getpid()}")
    meta_tmp.write_text(json.dumps(signature, indent=2) + "\n", encoding="utf-8")
    os.replace(meta_tmp, meta_path)
    return signature


class RunningStats:
    def __init__(self, width: int):
        self.count = 0
        self.total = np.zeros(width, dtype=np.float64)
        self.total_sq = np.zeros(width, dtype=np.float64)

    def update(self, values: np.ndarray) -> None:
        flat = np.asarray(values, dtype=np.float64).reshape(-1, self.total.size)
        self.count += len(flat)
        self.total += flat.sum(axis=0, dtype=np.float64)
        self.total_sq += np.square(flat).sum(axis=0, dtype=np.float64)

    def finish(self, std_floor: float) -> tuple[torch.Tensor, torch.Tensor]:
        mean = self.total / self.count
        variance = np.maximum(self.total_sq / self.count - np.square(mean), 0.0)
        std = np.maximum(np.sqrt(variance), std_floor)
        return torch.from_numpy(mean.astype(np.float32)), torch.from_numpy(std.astype(np.float32))


def compute_normalization_stats(
    arrays: SH5Arrays,
    train_episodes: list[int],
    *,
    std_floor: float = 1e-6,
    anchor_batch: int = 1024,
) -> tuple[dict[str, torch.Tensor], dict[str, int]]:
    accumulators = {
        "state": RunningStats(54),
        "action": RunningStats(54),
        "tactile_history": RunningStats(180),
        "tactile_future": RunningStats(180),
    }
    total_anchors = 0
    for episode in train_episodes:
        start, end = arrays.episode_ranges[episode]
        anchors = np.arange(start + 17, end - (ACTION_HORIZON - 1), dtype=np.int64)
        total_anchors += len(anchors)
        for offset in range(0, len(anchors), anchor_batch):
            current = anchors[offset:offset + anchor_batch]
            state_idx = current[:, None] + STATE_OFFSETS
            action_idx = current[:, None] + ACTION_OFFSETS
            history_idx = current[:, None] + TACTILE_HISTORY_OFFSETS
            future_idx = current[:, None] + TACTILE_FUTURE_OFFSETS
            accumulators["state"].update(arrays.state[state_idx])
            accumulators["action"].update(arrays.action[action_idx])
            accumulators["tactile_history"].update(
                arrays.tactile_representation(history_idx)
            )
            accumulators["tactile_future"].update(
                arrays.tactile_representation(future_idx)
            )
    result: dict[str, torch.Tensor] = {}
    counts: dict[str, int] = {"anchors": total_anchors}
    for name, accumulator in accumulators.items():
        mean, std = accumulator.finish(max(std_floor, 1.0 if name.startswith("tactile") else 0.01))
        result[f"{name}_mean"] = mean
        result[f"{name}_std"] = std
        counts[name] = accumulator.count
    if total_anchors != len(anchors_for(arrays, train_episodes)):
        raise AssertionError("normalization anchor count mismatch")
    for key, value in result.items():
        if not torch.isfinite(value).all():
            raise ValueError(f"{key} contains NaN/Inf")
        if key.endswith("_std") and not torch.all(value > 0):
            raise ValueError(f"{key} is not positive")
    return result, counts


def compute_combined_normalization_stats(
    sources: list[tuple[SH5Arrays, list[int]]],
    *,
    std_floor: float = 1e-6,
    anchor_batch: int = 1024,
) -> tuple[dict[str, torch.Tensor], dict[str, int], dict[str, int]]:
    """Fit one normalization contract over unique train windows from many roots."""
    accumulators = {
        "state": RunningStats(54),
        "action": RunningStats(54),
        "tactile_history": RunningStats(180),
        "tactile_future": RunningStats(180),
    }
    total_anchors = 0
    anchors_by_source: dict[str, int] = {}
    for arrays, train_episodes in sources:
        source_anchors = 0
        for episode in train_episodes:
            start, end = arrays.episode_ranges[int(episode)]
            anchors = np.arange(start + 17, end - (ACTION_HORIZON - 1), dtype=np.int64)
            total_anchors += len(anchors)
            source_anchors += len(anchors)
            for offset in range(0, len(anchors), anchor_batch):
                current = anchors[offset:offset + anchor_batch]
                state_idx = current[:, None] + STATE_OFFSETS
                action_idx = current[:, None] + ACTION_OFFSETS
                history_idx = current[:, None] + TACTILE_HISTORY_OFFSETS
                future_idx = current[:, None] + TACTILE_FUTURE_OFFSETS
                accumulators["state"].update(arrays.state[state_idx])
                accumulators["action"].update(arrays.action[action_idx])
                accumulators["tactile_history"].update(
                    arrays.tactile_representation(history_idx)
                )
                accumulators["tactile_future"].update(
                    arrays.tactile_representation(future_idx)
                )
        anchors_by_source[str(arrays.root)] = source_anchors
    result: dict[str, torch.Tensor] = {}
    counts: dict[str, int] = {"anchors": total_anchors}
    for name, accumulator in accumulators.items():
        mean, std = accumulator.finish(max(std_floor, 1.0 if name.startswith("tactile") else 0.01))
        result[f"{name}_mean"] = mean
        result[f"{name}_std"] = std
        counts[name] = accumulator.count
    for key, value in result.items():
        if not torch.isfinite(value).all():
            raise ValueError(f"{key} contains NaN/Inf")
        if key.endswith("_std") and not torch.all(value > 0):
            raise ValueError(f"{key} is not positive")
    return result, counts, anchors_by_source


class SH5WindowDataset(Dataset):
    def __init__(
        self,
        arrays: SH5Arrays,
        episodes: list[int],
        stats: dict[str, torch.Tensor],
        image_cache: Path | str,
        *,
        augment: bool,
        selected_anchors: np.ndarray | None = None,
    ):
        self.arrays = arrays
        self.episodes = list(episodes)
        self.stats = {key: torch.as_tensor(value).float() for key, value in stats.items()}
        self.image_cache_path = Path(image_cache)
        self.augment = augment
        all_anchors = anchors_for(arrays, episodes)
        self.anchors = all_anchors if selected_anchors is None else np.asarray(selected_anchors, dtype=np.int64)
        allowed = set(all_anchors.tolist())
        if any(int(anchor) not in allowed for anchor in self.anchors):
            raise ValueError("selected anchor is not valid for the requested split")
        self._image_cache = None

    def __len__(self) -> int:
        return len(self.anchors)

    def _images(self) -> np.memmap:
        if self._image_cache is None:
            self._image_cache = np.memmap(
                self.image_cache_path,
                dtype=np.uint8,
                mode="r",
                shape=(len(self.arrays.state), 188, 336, 3),
            )
        return self._image_cache

    @staticmethod
    def _robust_photometric_augmentation(image: torch.Tensor) -> torch.Tensor:
        """Camera-safe augmentation without breaking pixel/action geometry."""
        if torch.rand(()) < 0.8:
            brightness = float(torch.empty(()).uniform_(0.8, 1.2))
            contrast = float(torch.empty(()).uniform_(0.8, 1.2))
            saturation = float(torch.empty(()).uniform_(0.8, 1.2))
            image = image * brightness
            channel_mean = image.mean(dim=(-2, -1), keepdim=True)
            image = (image - channel_mean) * contrast + channel_mean
            gray = 0.2989 * image[0:1] + 0.5870 * image[1:2] + 0.1140 * image[2:3]
            image = (image - gray) * saturation + gray
        if torch.rand(()) < 0.3:
            gamma = float(torch.empty(()).uniform_(0.85, 1.15))
            image = image.clamp(0.0, 1.0).pow(gamma)
        if torch.rand(()) < 0.15:
            image = F.avg_pool2d(image.unsqueeze(0), 3, stride=1, padding=1).squeeze(0)
        if torch.rand(()) < 0.3:
            noise_std = float(torch.empty(()).uniform_(0.002, 0.012))
            image = image + torch.randn_like(image) * noise_std
        return image.clamp_(0.0, 1.0)

    def raw_window(self, anchor: int) -> dict[str, np.ndarray | int]:
        state = self.arrays.state[anchor + STATE_OFFSETS]
        action = self.arrays.action[anchor + ACTION_OFFSETS]
        tactile_history = self.arrays.tactile_representation(
            anchor + TACTILE_HISTORY_OFFSETS
        )
        tactile_future = self.arrays.tactile_representation(
            anchor + TACTILE_FUTURE_OFFSETS
        )
        return {
            "anchor": int(anchor),
            "episode_index": int(self.arrays.episode_index[anchor]),
            "frame_index": int(self.arrays.frame_index[anchor]),
            "state": state.copy(),
            "action": action.copy(),
            "tactile_history": tactile_history.copy(),
            "tactile_future": tactile_future.copy(),
        }

    def __getitem__(self, index: int) -> dict[str, torch.Tensor]:
        anchor = int(self.anchors[index])
        raw = self.raw_window(anchor)
        image_array = np.array(self._images()[anchor], copy=True)
        image = torch.from_numpy(image_array).permute(2, 0, 1)
        if not getattr(self, 'gpu_augmentation', False):
            image = image.float().div_(255.0)
            if self.augment:
                image = self._robust_photometric_augmentation(image)
            image = (image - IMAGE_MEAN) / IMAGE_STD
        state = torch.from_numpy(raw["state"])
        action = torch.from_numpy(raw["action"])
        tactile_history = torch.from_numpy(raw["tactile_history"])
        tactile_future = torch.from_numpy(raw["tactile_future"])
        state_normalized = (state - self.stats["state_mean"]) / self.stats["state_std"]
        tactile_history_normalized = (
            tactile_history - self.stats["tactile_history_mean"]
        ) / self.stats["tactile_history_std"]
        if self.augment:
            state_normalized = state_normalized + 0.005 * torch.randn_like(state_normalized)
            tactile_history_normalized = (
                tactile_history_normalized + 0.01 * torch.randn_like(tactile_history_normalized)
            )
        current_pressure = tactile_history[-1, :90]
        persistence_row = torch.cat([current_pressure, torch.zeros_like(current_pressure)])
        tactile_persistence = persistence_row.unsqueeze(0).expand(18, -1)
        tactile_persistence = (
            tactile_persistence - self.stats["tactile_future_mean"]
        ) / self.stats["tactile_future_std"]
        contact_mask = torch.stack([
            tactile_future[:, :45].amax(dim=-1) > 5.0,
            tactile_future[:, 45:90].amax(dim=-1) > 5.0,
        ], dim=-1)
        return {
            "anchor": torch.tensor(anchor, dtype=torch.int64),
            "episode_index": torch.tensor(raw["episode_index"], dtype=torch.int64),
            "frame_index": torch.tensor(raw["frame_index"], dtype=torch.int64),
            "image": image,
            "state": state_normalized,
            "action": (action - self.stats["action_mean"]) / self.stats["action_std"],
            "tactile_history": tactile_history_normalized,
            "tactile_future": (
                tactile_future - self.stats["tactile_future_mean"]
            ) / self.stats["tactile_future_std"],
            "tactile_persistence": tactile_persistence,
            "tactile_contact_mask": contact_mask,
        }


def to_device(batch: dict[str, torch.Tensor], device: torch.device) -> dict[str, torch.Tensor]:
    return {
        key: value.to(device, non_blocking=True) if torch.is_tensor(value) else value
        for key, value in batch.items()
    }

