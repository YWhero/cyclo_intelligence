"""Exercise routing and the code boundary without PyTorch or a real robot."""
from pathlib import Path
import json
import sys
import tempfile
import unittest
from unittest.mock import patch

from runtime import guidedvla
from runtime.checkpoint_runtime import checkpoint_runtime


class GuidedBundleTests(unittest.TestCase):
    def setUp(self):
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        self.root = root = Path(folder.name)
        (root / "config.json").write_text(json.dumps({"model_type": "Gr00tN1d7", "use_ttg": True}))
        (root / "processor").mkdir()
        (root / "processor/processor_config.json").write_text("{}")
        (root / "retained.json").write_text('{"best":{"step":7000},"latest":10000}')
        for step in (7000, 10000):
            directory = root / f"checkpoint-{step}"
            directory.mkdir()
            (directory / "sha256.json").write_text("{}")
        for name in ("guided.py", "policy.py", "da3.safetensors", "vlm.safetensors"):
            (root / name).touch()
        hashes = {str(f.relative_to(root)): guidedvla.digest(f) for f in root.rglob("*") if f.is_file()}
        check = patch.object(guidedvla, "HASHES", hashes)
        check.start()
        self.addCleanup(check.stop)

    def test_routing_uses_best_by_default_and_honors_explicit_selection(self):
        for name, step in (("", 7000), ("checkpoint-7000", 7000), ("checkpoint-10000", 10000)):
            with self.subTest(name=name):
                path = self.root / name
                self.assertEqual(checkpoint_runtime(path), "guidedvla")
                self.assertEqual(guidedvla.bundle_paths(path), (self.root, self.root / f"checkpoint-{step}"))

    def test_missing_depth_does_not_fall_back_to_extended(self):
        (self.root / "da3.safetensors").unlink()
        with self.assertRaisesRegex(ValueError, "Incomplete GuidedVLA"):
            checkpoint_runtime(self.root)

    def test_unknown_step_and_modified_checksum_list_rejected(self):
        with self.assertRaisesRegex(ValueError, "Unknown GuidedVLA"):
            guidedvla.bundle_paths(self.root / "checkpoint-1234")
        (self.root / "checkpoint-7000/sha256.json").write_text('{"new":"invalid"}')
        with self.assertRaisesRegex(ValueError, "checksum mismatch"):
            guidedvla.bundle_paths(self.root)

    def test_writable_source_never_on_path(self):
        (self.root / "rogue.py").touch()
        with guidedvla.guided_source(self.root):
            stage = Path(sys.path[0])
            self.assertNotEqual(stage, self.root)
            self.assertTrue((stage / "guided.py").exists())
            self.assertFalse((stage / "rogue.py").exists())
        self.assertFalse(stage.exists())
        (self.root / "guided.py").write_text("raise Exception")
        with self.assertRaisesRegex(ValueError, "Unrecognized GuidedVLA code"):
            with guidedvla.guided_source(self.root):
                self.fail("Modified source accepted")
