import sys
import unittest
from pathlib import Path

import torch


YOPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(YOPO_ROOT))

from loss.safety_loss import SafetyLoss  # noqa: E402


def cost_profile(far_weight):
    loss = SafetyLoss.__new__(SafetyLoss)
    loss.d0 = 1.2
    loss.r = 0.6
    loss.far_weight = far_weight
    loss.far_r = 1.2
    return loss


class SafetyLossProfileTest(unittest.TestCase):
    def test_zero_far_weight_is_original_yopo_cost(self):
        distance = torch.tensor([0.0, 1.2, 3.0, 5.0])
        loss = cost_profile(0.0)
        expected = torch.exp(-(distance - 1.2) / 0.6)
        torch.testing.assert_close(loss.cost_function(distance), expected)

    def test_far_term_preserves_and_strengthens_near_cost(self):
        distance = torch.tensor([0.0, 1.2, 3.0, 4.0, 5.0])
        original = cost_profile(0.0).cost_function(distance)
        dual = cost_profile(0.15).cost_function(distance)
        self.assertTrue(torch.all(dual > original))
        # 远场增强比例应随距离增大，不能以削弱贴障代价为代价。
        ratio = dual / original
        self.assertGreater(float(ratio[-1]), float(ratio[0]))


if __name__ == "__main__":
    unittest.main()
