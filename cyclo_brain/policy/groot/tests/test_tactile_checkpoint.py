"""CPU checks of the real tactile code, without loading the VLM or ROS.

Set GROOT_TACTILE_CHECKPOINT to also load the eight tactile weight tensors
from a real checkpoint. Only those tensors are read, not the multi-GB shards.
"""
import ast
import importlib.util
import json
import os
from pathlib import Path
from types import SimpleNamespace
import unittest

import numpy as np

try:
    import torch
except ImportError:
    torch = None


OVERLAY = Path(__file__).resolve().parents[1] / "model_overrides"


def source_method(relative, class_name, method_name):
    path = OVERLAY / relative
    tree = ast.parse(path.read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == class_name)
    method = next(n for n in cls.body if isinstance(n, ast.FunctionDef) and n.name == method_name)
    namespace = {"torch": torch, "np": np}
    exec(compile(ast.Module(body=[method], type_ignores=[]), str(path), "exec"), namespace)
    return namespace[method_name]


@unittest.skipIf(torch is None, "PyTorch is available in the GR00T policy image")
class TactileModelTests(unittest.TestCase):
    def setUp(self):
        path = OVERLAY / "gr00t/model/modules/tactile_encoders.py"
        spec = importlib.util.spec_from_file_location("tactile_encoders_under_test", path)
        module = importlib.util.module_from_spec(spec)
        spec.loader.exec_module(module)
        self.encoder = module.build_tactile_encoder("finger_mlp", 32, (2, 5, 9)).eval()
        self.pack_state = source_method(
            "gr00t/model/gr00t_n1d7/processing_gr00t_n1d7.py",
            "Gr00tN1d7Processor", "_pack_state",
        )
        self.encode_state = source_method(
            "gr00t/model/gr00t_n1d7/gr00t_n1d7.py",
            "Gr00tN1d7ActionHead", "_encode_state",
        )
        self.processor = SimpleNamespace(
            use_tactile=True, tactile_state_keys=["tactile_left", "tactile_right"],
            tactile_input_shape=(2, 5, 9), tactile_embed_dim=32, max_state_dim=132,
        )
        self.keys = ["left_arm", "right_arm", "left_hand", "right_hand", "tactile_left", "tactile_right"]
        self.normalized = {
            key: np.full((1, 1, dim), i / 10, dtype=np.float32)
            for i, (key, dim) in enumerate(zip(self.keys, [7, 7, 20, 20, 45, 45]))
        }

    def test_processor_separates_ordered_pressures_from_padded_joint_state(self):
        result = self.pack_state(self.processor, self.normalized, self.keys)
        self.assertEqual(tuple(result["state"].shape), (1, 1, 132))
        self.assertEqual(tuple(result["tactile"].shape), (1, 1, 2, 5, 9))
        np.testing.assert_array_equal(result["tactile"][0, 0, 0].numpy(), np.full((5, 9), .4, np.float32))
        np.testing.assert_array_equal(result["tactile"][0, 0, 1].numpy(), np.full((5, 9), .5, np.float32))
        self.assertEqual(torch.count_nonzero(result["state"][..., 54:]).item(), 0)
        with self.assertRaisesRegex(ValueError, "dimensions do not match"):
            self.normalized["tactile_left"] = np.zeros((1, 1, 44), np.float32)
            self.pack_state(self.processor, self.normalized, self.keys)

    def test_actual_model_method_places_tactile_in_final_32_slots(self):
        result = self.pack_state(self.processor, self.normalized, self.keys)
        model = SimpleNamespace(
            config=SimpleNamespace(state_history_length=1, max_state_dim=132,
                                   tactile_input_shape=(2, 5, 9), tactile_embed_dim=32),
            tactile_encoder=self.encoder,
            state_encoder=lambda state, embodiment_id: state,
        )
        class Inputs(dict):
            __getattr__ = dict.__getitem__
        action_input = Inputs(**result, embodiment_id=torch.tensor([10]))
        encoded = self.encode_state(model, action_input)
        torch.testing.assert_close(encoded[..., :100], result["state"][..., :100])
        torch.testing.assert_close(encoded[..., 100:], self.encoder(result["tactile"]))
        self.assertTrue(torch.isfinite(encoded).all())
        action_input.pop("tactile")
        with self.assertRaisesRegex(ValueError, "tactile must have shape"):
            self.encode_state(model, action_input)

    def test_non_tactile_model_keeps_standard_state_shape(self):
        self.processor.use_tactile = False
        result = self.pack_state(self.processor, self.normalized, self.keys[:4])
        self.assertNotIn("tactile", result)
        self.assertEqual(tuple(result["state"].shape), (1, 1, 132))

    def test_real_checkpoint_tactile_weights_load_strictly_and_respond_to_touch(self):
        location = os.environ.get("GROOT_TACTILE_CHECKPOINT")
        if not location:
            self.skipTest("Set GROOT_TACTILE_CHECKPOINT for the real-weight check")
        checkpoint = Path(location)
        config = json.loads((checkpoint / "config.json").read_text())
        processor = json.loads((checkpoint / "processor_config.json").read_text())["processor_kwargs"]
        self.assertTrue(config["use_tactile"])
        self.assertEqual(config["tactile_encoder"], "finger_mlp")
        for key in ["tactile_input_shape", "tactile_embed_dim", "tactile_state_keys", "max_state_dim"]:
            self.assertEqual(config[key], processor[key])
        weight_map = json.loads((checkpoint / "model.safetensors.index.json").read_text())["weight_map"]
        prefix = "action_head.tactile_encoder."
        weights = {}
        for shard in set(value for key, value in weight_map.items() if key.startswith(prefix)):
            with (checkpoint / shard).open("rb") as stream:
                header_size = int.from_bytes(stream.read(8), "little")
                header = json.loads(stream.read(header_size))
                for key, info in header.items():
                    if not key.startswith(prefix):
                        continue
                    self.assertEqual(info["dtype"], "F32")
                    start, end = info["data_offsets"]
                    stream.seek(8 + header_size + start)
                    weights[key[len(prefix):]] = torch.frombuffer(
                        bytearray(stream.read(end - start)), dtype=torch.float32,
                    ).clone().reshape(info["shape"])
        self.assertEqual(len(weights), 8)
        self.encoder.load_state_dict(weights, strict=True)
        stats = json.loads((checkpoint / "statistics.json").read_text())["new_embodiment"]["state"]
        normalized = []
        for key in config["tactile_state_keys"]:
            stat = stats[key]
            low, high = np.array(stat["q01"]), np.array(stat["q99"])
            normalized.append(np.clip(2 * (np.full(45, 128) - low) / np.maximum(high-low, 1e-8) - 1, -1, 1))
        pressures = torch.tensor(np.concatenate(normalized).reshape(1, 1, 2, 5, 9), dtype=torch.float32)
        with torch.inference_mode():
            features = self.encoder(pressures)
            changed = self.encoder(pressures + .3)
        self.assertEqual(tuple(features.shape), (1, 1, 32))
        self.assertTrue(torch.isfinite(features).all())
        self.assertFalse(torch.allclose(features, changed))


if __name__ == "__main__":
    unittest.main()
