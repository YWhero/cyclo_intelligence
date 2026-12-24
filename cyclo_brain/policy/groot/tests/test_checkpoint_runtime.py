import importlib.util
import json
from pathlib import Path
import tempfile
import unittest

MODULE = Path(__file__).resolve().parents[1] / "runtime/checkpoint_runtime.py"
spec = importlib.util.spec_from_file_location("checkpoint_runtime", MODULE)
runtime = importlib.util.module_from_spec(spec)
spec.loader.exec_module(runtime)


class CheckpointRuntimeTests(unittest.TestCase):
    def classify(self, model, processor, nested=False, weights=None):
        with tempfile.TemporaryDirectory() as folder:
            root = Path(folder)
            (root / "config.json").write_text(json.dumps({"model_type": "Gr00tN1d7", **model}))
            if weights is not None:
                (root / "model.safetensors.index.json").write_text(json.dumps({"weight_map": weights}))
            directory = root / "processor" if nested else root
            directory.mkdir(exist_ok=True)
            (directory / "processor_config.json").write_text(json.dumps({"processor_kwargs": processor}))
            return runtime.checkpoint_runtime(root)

    def test_standard_and_explicitly_disabled_extensions(self):
        self.assertEqual(self.classify({}, {}, nested=True), "standard")
        self.assertEqual(self.classify({"use_latent_mode": False, "latent_mode_dim": 32}, {}), "standard")

    def test_extensions_select_the_fork_independently(self):
        for key in runtime.FEATURES:
            with self.subTest(key=key):
                self.assertEqual(self.classify({key: True}, {}), "extended")

    def test_reject_mislabeled_latent_weights_before_loading(self):
        with self.assertRaisesRegex(ValueError, "weight index disagree on use_latent_mode"):
            self.classify({}, {}, weights={"action_head.mode_encoder.0.weight": "shard"})

    def test_reject_invalid_or_conflicting_metadata(self):
        for model, processor in [
            ({"model_type": "Gr00tN1d6"}, {}),
            ({"use_tactile": "false"}, {}),
            ({"use_ttg": True}, {"use_ttg": False}),
            ({}, {"use_tactile": True}),
            ({"molmo_overlay_id": "required"}, {}),
        ]:
            with self.subTest(model=model, processor=processor), self.assertRaises(ValueError):
                self.classify(model, processor)
