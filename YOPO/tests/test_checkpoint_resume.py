import random
import sys
import tempfile
import unittest
from pathlib import Path

import numpy as np
import torch

YOPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(YOPO_ROOT))

from policy.yopo_trainer import (  # noqa: E402
    capture_rng_state,
    dataset_fingerprint,
    load_checkpoint_file,
    restore_rng_state,
)
from train_yopo import parser  # noqa: E402


class CheckpointResumeTest(unittest.TestCase):
    def test_new_and_legacy_checkpoint_loading(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            model = torch.nn.Linear(2, 1)
            optimizer = torch.optim.AdamW(model.parameters())
            new_checkpoint = {
                "format_version": 2,
                "model_state_dict": model.state_dict(),
                "optimizer_state_dict": optimizer.state_dict(),
                "epoch": 10,
                "rng_state": capture_rng_state(),
                "config_snapshot": {"velocity": 16.0},
                "parent_checkpoint_sha256": "abc",
                "data_fingerprint": {"digest": "def"},
            }
            new_path = root / "new.pth"
            legacy_path = root / "legacy.pth"
            torch.save(new_checkpoint, new_path)
            torch.save(model.state_dict(), legacy_path)

            model_state, metadata = load_checkpoint_file(new_path)
            self.assertEqual(model_state.keys(), model.state_dict().keys())
            self.assertEqual(metadata["epoch"], 10)
            self.assertIn("optimizer_state_dict", metadata)

            model_state, metadata = load_checkpoint_file(legacy_path)
            self.assertEqual(model_state.keys(), model.state_dict().keys())
            self.assertIsNone(metadata)

    def test_rng_state_round_trip(self):
        random.seed(13)
        np.random.seed(13)
        torch.manual_seed(13)
        state = capture_rng_state()
        expected = (random.random(), np.random.random(), torch.rand(1).item())

        restore_rng_state(state)
        actual = (random.random(), np.random.random(), torch.rand(1).item())
        self.assertEqual(actual, expected)

    def test_dataset_fingerprint_changes_with_manifest(self):
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            first = root / "map1" / "img.png"
            first.parent.mkdir()
            first.write_bytes(b"one")
            before = dataset_fingerprint(root)

            second = root / "map2" / "img.png"
            second.parent.mkdir()
            second.write_bytes(b"two")
            after = dataset_fingerprint(root)

            self.assertEqual(before["file_count"], 1)
            self.assertEqual(after["file_count"], 2)
            self.assertNotEqual(before["digest"], after["digest"])

    def test_finetune_flag_is_explicit(self):
        args = parser().parse_args(
            [
                "--pretrained=1",
                "--trial=54",
                "--epoch=30",
                "--output_trial=55",
                "--additional-epochs=10",
                "--learning-rate=3e-5",
                "--finetune-reset-optimizer",
            ]
        )
        self.assertTrue(args.finetune_reset_optimizer)
        self.assertEqual(args.trial, 54)
        self.assertEqual(args.epoch, 30)
        self.assertEqual(args.learning_rate, 3e-5)

    def test_learning_rate_default_is_backward_compatible(self):
        args = parser().parse_args(["--additional-epochs=10"])
        self.assertEqual(args.learning_rate, 1.5e-4)


if __name__ == "__main__":
    unittest.main()
