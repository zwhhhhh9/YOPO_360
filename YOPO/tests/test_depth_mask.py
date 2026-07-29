import sys
import unittest
from pathlib import Path

import numpy as np

YOPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(YOPO_ROOT))

from policy.depth_mask import (  # noqa: E402
    _wrapped_horizontal_distance,
    fill_invalid_depth,
    structured_mask_dropout,
    valid_depth_mask,
)


SETTINGS = {
    "enabled": True,
    "probability": 1.0,
    "hole_count": [1, 4],
    "hole_width_fraction": [0.02, 0.12],
    "hole_height_fraction": [0.03, 0.20],
    "band_probability": 0.35,
    "dropout_ratio": [0.05, 0.35],
    "min_valid_ratio": 0.60,
    "fill_mode": "valid_mean",
}


class DepthMaskTest(unittest.TestCase):
    def test_validity_and_fill_contract(self):
        depth = np.array([[0.5, np.nan], [0.0, 1.0]], dtype=np.float32)
        mask = np.array([[255, 255], [255, 0]], dtype=np.uint8)
        valid = valid_depth_mask(depth, mask, threshold=127, minimum_depth=0.01)
        self.assertEqual(valid.tolist(), [[True, False], [False, False]])
        filled = fill_invalid_depth(depth, valid)
        self.assertTrue(np.isfinite(filled).all())
        self.assertTrue(np.allclose(filled, 0.5))

    def test_structured_dropout_is_reproducible_and_bounded(self):
        valid = np.ones((192, 384), dtype=bool)
        first, first_ratio = structured_mask_dropout(
            valid, SETTINGS, np.random.default_rng(42)
        )
        second, second_ratio = structured_mask_dropout(
            valid, SETTINGS, np.random.default_rng(42)
        )
        self.assertTrue(np.array_equal(first, second))
        self.assertEqual(first_ratio, second_ratio)
        self.assertEqual(first.dtype, bool)
        self.assertTrue(0.05 <= first_ratio <= 0.35)
        self.assertGreaterEqual(first.mean(), 0.60)

    def test_validation_style_disabled_augmentation_is_bitwise_unchanged(self):
        valid = np.random.default_rng(2).random((32, 64)) > 0.1
        settings = dict(SETTINGS, enabled=False)
        output, ratio = structured_mask_dropout(
            valid, settings, np.random.default_rng(3)
        )
        self.assertTrue(np.array_equal(output, valid))
        self.assertEqual(ratio, 0.0)

    def test_erp_distance_wraps_across_horizontal_seam(self):
        distances = _wrapped_horizontal_distance(
            np.arange(384, dtype=np.float32), center=0.0, width=384
        )
        self.assertEqual(distances[0], 0)
        self.assertEqual(distances[383], 1)
        self.assertEqual(distances[192], 192)


if __name__ == "__main__":
    unittest.main()
