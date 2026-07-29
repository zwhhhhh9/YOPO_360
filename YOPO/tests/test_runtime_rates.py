import sys
import unittest
from collections import deque
from pathlib import Path

import numpy as np

YOPO_ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(YOPO_ROOT))

import rospy  # noqa: E402
from geometry_msgs.msg import PoseStamped  # noqa: E402
from nav_msgs.msg import Odometry  # noqa: E402

from test_yopo_ros import (  # noqa: E402
    RuntimeRateGate,
    YopoNet,
    _window_rate,
    parser,
    resolve_runtime_settings,
    total_tilt_deg,
)
from scipy.spatial.transform import Rotation as R  # noqa: E402


class PublisherCapture:
    def __init__(self):
        self.messages = []

    def publish(self, message):
        self.messages.append(message)


class RuntimeRateTest(unittest.TestCase):
    def test_total_tilt_uses_body_z_against_world_z(self):
        self.assertAlmostEqual(total_tilt_deg(R.identity()), 0.0)
        self.assertAlmostEqual(
            total_tilt_deg(R.from_euler("X", 60.0, degrees=True)),
            60.0,
        )
        # Yaw does not change total tilt.
        self.assertAlmostEqual(
            total_tilt_deg(
                R.from_euler("ZYX", [135.0, 30.0, 0.0], degrees=True)
            ),
            30.0,
        )

    def test_window_rate_counts_every_available_frame(self):
        self.assertAlmostEqual(_window_rate([0.0, 0.02, 0.04]), 50.0)
        gate = RuntimeRateGate()
        self.assertTrue(gate.try_begin(0.0))
        gate.finish()
        self.assertTrue(gate.try_begin(0.01))
        gate.finish()
        self.assertTrue(gate.try_begin(0.02))
        gate.finish()
        snapshot = gate.snapshot()
        self.assertEqual(snapshot["total_depth_inputs"], 3)
        self.assertEqual(snapshot["dropped_depth_inputs"], 0)
        self.assertAlmostEqual(snapshot["replan_hz"], 100.0)
        self.assertAlmostEqual(snapshot["p95_depth_interval_ms"], 10.0)

    def test_busy_work_is_dropped_without_queueing(self):
        gate = RuntimeRateGate()
        self.assertTrue(gate.try_begin(1.0))
        self.assertFalse(gate.try_begin(1.001))
        gate.finish()
        self.assertTrue(gate.try_begin(1.002))
        gate.finish()
        self.assertEqual(gate.snapshot()["dropped_depth_inputs"], 1)

    def test_replan_parser_option_was_removed(self):
        with self.assertRaises(SystemExit):
            parser().parse_args(["--replan_fps=15"])

    def test_runtime_mode_defaults_separate_sim_and_real_rates(self):
        sim = parser().parse_args([])
        self.assertEqual(
            resolve_runtime_settings(sim),
            (33, "/sim/odom", True),
        )

        real = parser().parse_args(["--runtime-mode=real"])
        self.assertEqual(
            resolve_runtime_settings(real),
            (15, "/vins_estimator/imu_propagate", False),
        )

        sim_50 = parser().parse_args(
            ["--runtime-mode=simulator", "--expected-depth-fps=50"]
        )
        self.assertEqual(resolve_runtime_settings(sim_50)[0], 50)

    def test_control_rate_defaults_to_200_hz_and_supports_50_hz(self):
        default_args = parser().parse_args([])
        self.assertEqual(default_args.control_rate_hz, 200.0)
        self.assertAlmostEqual(1.0 / default_args.control_rate_hz, 0.005)

        compatibility_args = parser().parse_args(
            ["--control-rate-hz=50"]
        )
        self.assertEqual(compatibility_args.control_rate_hz, 50.0)
        self.assertAlmostEqual(
            1.0 / compatibility_args.control_rate_hz,
            0.02,
        )

    def test_control_rate_rejects_non_positive_or_non_finite_values(self):
        for value in ("0", "-1", "nan", "inf"):
            with self.subTest(value=value), self.assertRaises(SystemExit):
                parser().parse_args([f"--control-rate-hz={value}"])

    def test_flight_path_is_bounded_and_survives_new_goal(self):
        node = YopoNet.__new__(YopoNet)
        node.path_poses = deque(maxlen=6000)
        node.path_sample_period_s = 0.1
        node.path_publish_period_s = 1e9
        node.last_path_sample_time = None
        node.last_path_publish_time = None
        node.flight_path_pub = PublisherCapture()
        node.fixed_height = 0.8
        node.arrive = False

        odom = Odometry()
        odom.header.frame_id = "world"
        for index in range(6005):
            odom.header.stamp = rospy.Time.from_sec(index * 0.11 + 1.0)
            odom.pose.pose.position.x = float(index)
            node.update_flight_path(odom)

        self.assertEqual(len(node.path_poses), 6000)
        self.assertEqual(node.path_poses[0].header.frame_id, "world")
        before_goal = len(node.path_poses)
        goal = PoseStamped()
        goal.pose.position.x = 100.0
        goal.pose.position.y = 2.0
        node.callback_set_goal(goal)
        self.assertEqual(len(node.path_poses), before_goal)
        self.assertTrue(node.flight_path_pub.messages)
        self.assertLessEqual(
            len(node.flight_path_pub.messages[-1].poses), 6000
        )

    def test_original_yopo_arrival_distance_uses_strict_less_than(self):
        node = YopoNet.__new__(YopoNet)
        node.desire_init = True
        node.goal = np.array([0.0, 0.0, 0.8])
        node.arrival_distance_m = 4.0
        node.arrive = False
        node.update_flight_path = lambda _odom: None
        node.publish_flight_status = lambda _odom: None

        odom = Odometry()
        odom.pose.pose.position.z = 0.8
        odom.pose.pose.position.x = 4.0
        node.callback_odometry(odom)
        self.assertFalse(node.arrive)

        odom.pose.pose.position.x = 3.99
        node.callback_odometry(odom)
        self.assertTrue(node.arrive)

if __name__ == "__main__":
    unittest.main()
