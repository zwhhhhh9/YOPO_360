import sys
import unittest
from pathlib import Path

import numpy as np


YOPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(YOPO_ROOT))

from policy.yopo_dataset import YOPODataset  # noqa: E402


class AccelerationMixtureTest(unittest.TestCase):
    def make_dataset(self, mixture):
        dataset = YOPODataset.__new__(YOPODataset)
        dataset.acc_max = 14.0
        dataset.a_mean = np.zeros(3)
        dataset.a_std = np.array([0.5, 0.5, 0.3])
        dataset.acceleration_mixture = mixture
        return dataset

    def test_legacy_gaussian_stays_bounded(self):
        np.random.seed(7)
        dataset = self.make_dataset(None)
        norms = [np.linalg.norm(dataset._sample_acceleration()) for _ in range(500)]
        self.assertTrue(all(value < 16.8 for value in norms))

    def test_structured_mixture_respects_bins_and_weights(self):
        np.random.seed(11)
        mixture = [
            [0.0, 6.0, 0.20],
            [6.0, 10.0, 0.35],
            [10.0, 14.0, 0.35],
            [14.0, 16.8, 0.10],
        ]
        dataset = self.make_dataset(mixture)
        norms = np.asarray(
            [np.linalg.norm(dataset._sample_acceleration()) for _ in range(20000)]
        )
        self.assertGreaterEqual(float(norms.min()), 0.0)
        self.assertLess(float(norms.max()), 16.8)
        observed = [
            np.mean((norms >= minimum) & (norms < maximum))
            for minimum, maximum, _ in mixture
        ]
        np.testing.assert_allclose(
            observed, [item[2] for item in mixture], atol=0.015
        )

    def test_direction_keeps_horizontal_bias(self):
        np.random.seed(19)
        dataset = self.make_dataset([[10.0, 14.0, 1.0]])
        samples = np.asarray(
            [dataset._sample_acceleration() for _ in range(5000)]
        )
        self.assertGreater(np.std(samples[:, 0]), np.std(samples[:, 2]))
        self.assertGreater(np.std(samples[:, 1]), np.std(samples[:, 2]))


if __name__ == "__main__":
    unittest.main()
