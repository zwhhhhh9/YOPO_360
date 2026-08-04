import rospy
import std_msgs.msg
import message_filters
from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import PoseStamped
from threading import Lock
from sensor_msgs.msg import PointCloud2, PointField, Image
from sensor_msgs import point_cloud2
from diagnostic_msgs.msg import DiagnosticArray, DiagnosticStatus, KeyValue

import cv2
import copy
import os
import time
import torch
import numpy as np
import argparse
from collections import deque
from scipy.spatial.transform import Rotation as R

from config.config import cfg
from control_msg import PositionCommand
from policy.yopo_network import YopoNetwork
from policy.depth_mask import fill_invalid_depth, valid_depth_mask
from policy.poly_solver import *
from policy.state_transform import *

try:
    from torch2trt import TRTModule
except ImportError:
    print("tensorrt not found.")


def _window_rate(timestamps):
    if len(timestamps) < 2:
        return 0.0
    duration = timestamps[-1] - timestamps[0]
    return (len(timestamps) - 1) / duration if duration > 0 else 0.0


def total_tilt_deg(body_rotation):
    """返回机体 Z 轴相对世界 Z 轴的总倾角，范围为 0~180°。"""
    cos_tilt = np.clip(body_rotation.as_matrix()[2, 2], -1.0, 1.0)
    return float(np.degrees(np.arccos(cos_tilt)))


class RuntimeRateGate:
    """Drop overlapping frames instead of queueing stale perception work."""

    def __init__(self, window_size=120):
        self.input_times = deque(maxlen=window_size)
        self.replan_times = deque(maxlen=window_size)
        self.total_inputs = 0
        self.dropped_inputs = 0
        self._state_lock = Lock()
        self._busy_lock = Lock()

    def try_begin(self, now):
        with self._state_lock:
            self.total_inputs += 1
            self.input_times.append(now)
        if not self._busy_lock.acquire(blocking=False):
            with self._state_lock:
                self.dropped_inputs += 1
            return False
        with self._state_lock:
            self.replan_times.append(now)
        return True

    def finish(self):
        self._busy_lock.release()

    def snapshot(self):
        with self._state_lock:
            input_times = list(self.input_times)
            replan_times = list(self.replan_times)
            total_inputs = self.total_inputs
            dropped_inputs = self.dropped_inputs
        input_intervals_ms = (
            1000.0 * np.diff(np.asarray(input_times, dtype=np.float64))
            if len(input_times) >= 2
            else np.asarray([], dtype=np.float64)
        )
        return {
            "depth_input_hz": _window_rate(input_times),
            "replan_hz": _window_rate(replan_times),
            "p95_depth_interval_ms": (
                float(np.percentile(input_intervals_ms, 95))
                if len(input_intervals_ms)
                else 0.0
            ),
            "dropped_depth_pct": (
                100.0 * dropped_inputs / total_inputs if total_inputs else 0.0
            ),
            "total_depth_inputs": total_inputs,
            "dropped_depth_inputs": dropped_inputs,
        }


class YopoNet:
    def __init__(self, config, weight):
        self.config = config
        rospy.init_node('yopo_net', anonymous=False)
        # load params
        cfg["train"] = False
        self.height = cfg['image_height']
        self.width = cfg['image_width']
        self.in_channels = int(cfg['image_channels'])
        self.fixed_height = cfg['fixed_height']
        self.min_dis = 0.04
        self.max_dis = float(cfg["depth_max_m"])
        self.mask_valid_threshold = int(cfg["depth_mask_threshold"])
        self.mask_value_min = 0
        self.mask_value_max = 255
        self.goal = np.array(self.config['goal'])
        self.plan_from_reference = self.config['plan_from_reference']
        self.use_trt = self.config['use_tensorrt']
        self.verbose = self.config['verbose']
        self.visualize = self.config['visualize']
        # ERP / yaw-locked: camera frame coincides with body frame (no fixed pitch offset).
        self.Rotation_bc = R.from_euler('ZYX', [0, self.config['pitch_angle_deg'], 0], degrees=True).as_matrix()
        self.use_leveled_depth = bool(self.config.get('use_leveled_depth', True))
        self.lock_yaw = bool(self.config.get('lock_yaw', True))
        self.runtime_mode = str(self.config.get("runtime_mode", "simulator"))
        self.expected_depth_fps = float(
            self.config.get(
                "expected_depth_fps",
                15.0 if self.runtime_mode == "real" else 33.0,
            )
        )
        self.control_rate_hz = float(
            self.config.get("control_rate_hz", 200.0)
        )
        if self.runtime_mode not in ("simulator", "real"):
            raise ValueError(
                "runtime_mode must be 'simulator' or 'real', got "
                f"{self.runtime_mode!r}"
            )
        if self.expected_depth_fps not in (15.0, 33.0, 50.0):
            raise ValueError(
                "expected_depth_fps must be one of 15, 33 or 50 Hz, got "
                f"{self.expected_depth_fps:g}"
            )
        if not np.isfinite(self.control_rate_hz) or self.control_rate_hz <= 0:
            raise ValueError(
                "control_rate_hz must be a positive finite number, got "
                f"{self.control_rate_hz!r}"
            )
        self.depth_rate_tolerance_ratio = 0.10
        try:
            self.cruise_target_mps = float(cfg["cruise_target_mps"])
        except KeyError:
            # Older profiles did not distinguish the mission target from the
            # network/lattice capacity. Keep their intended 15 m/s target.
            self.cruise_target_mps = 15.0
        self.device = "cuda" if torch.cuda.is_available() else "cpu"

        # variables
        self.odom = Odometry()
        self.odom_init = False
        self.last_yaw = 0.0
        self.initial_yaw = None   # 仿真初始化时的 yaw, 只捕获一次, lock_yaw 飞行全程保持不变
        self.ctrl_dt = 1.0 / self.control_rate_hz
        self.ctrl_time = None
        self.desire_init = False
        self.arrive = False
        self.desire_pos = None
        self.desire_vel = None
        self.desire_acc = None
        self.optimal_poly_x = None
        self.optimal_poly_y = None
        self.optimal_poly_z = None
        self.lock = Lock()
        self.last_control_msg = None
        self.state_transform = StateTransform()
        self.lattice_primitive = LatticePrimitive.get_instance()
        self.traj_time = self.lattice_primitive.segment_time

        def config_value(key, default):
            try:
                return cfg[key]
            except KeyError:
                return default

        # 原版 YOPO 使用单一距离阈值判断到达，不根据当前速度提前制动。
        # 默认值 4.0 m 与官方原版一致；若要采用原 YOPO_360 的 2 m 判定，
        # 只需在 config/traj_opt.yaml 中把 arrival_distance_m 改为 2.0。
        self.arrival_distance_m = float(
            config_value("arrival_distance_m", 4.0)
        )
        if self.arrival_distance_m <= 0:
            raise ValueError("arrival_distance_m must be positive")
        self.controller_accel_hard_cap_mps2 = float(
            config_value("controller_accel_hard_cap_mps2", 25.0)
        )
        self.controller_max_tilt_deg = float(
            rospy.get_param(
                "/network_controller_node/max_tilt_deg",
                60.0,
            )
        )
        self.goal_distance_m = float("inf")

        # eval
        self.time_forward = 0.0
        self.time_process = 0.0
        self.time_prepare = 0.0
        self.time_interpolation = 0.0
        self.time_visualize = 0.0
        self.count = 0
        self.depth_valid_ratio = 0.0
        self.last_inference_ms = 0.0
        self.last_total_ms = 0.0
        self.last_action_id = -1
        self.last_flight_status_time = rospy.Time(0)
        self.last_depth_age_ms = 0.0
        self.rate_gate = RuntimeRateGate()
        self.path_poses = deque(maxlen=6000)
        self.path_sample_period_s = 0.1
        self.path_publish_period_s = 0.2
        self.last_path_sample_time = None
        self.last_path_publish_time = None

        # Load Network
        if self.use_trt:
            self.policy = TRTModule()
            self.policy.load_state_dict(torch.load(weight))
        else:
            try:
                payload = torch.load(weight, map_location="cpu", weights_only=True)
            except TypeError:
                payload = torch.load(weight, map_location="cpu")
            state_dict = (
                payload["model_state_dict"]
                if isinstance(payload, dict) and "model_state_dict" in payload
                else payload
            )
            self.policy = YopoNetwork()
            self.policy.load_state_dict(state_dict)
            self.policy = self.policy.to(self.device)
            self.policy.eval()
        self.warm_up()

        # ros publisher
        self.lattice_traj_pub = rospy.Publisher("/yopo_net/lattice_trajs_visual", PointCloud2, queue_size=1)
        self.best_traj_pub = rospy.Publisher("/yopo_net/best_traj_visual", PointCloud2, queue_size=1)
        self.all_trajs_pub = rospy.Publisher("/yopo_net/trajs_visual", PointCloud2, queue_size=1)
        self.flight_status_pub = rospy.Publisher(
            "/yopo_net/flight_status", DiagnosticArray, queue_size=1)
        self.flight_path_pub = rospy.Publisher(
            "/yopo_net/flight_path", Path, queue_size=1)
        self.ctrl_pub = rospy.Publisher(self.config["ctrl_topic"], PositionCommand, queue_size=1)
        # ros subscriber
        self.odom_sub = rospy.Subscriber(self.config['odom_topic'], Odometry, self.callback_odometry, queue_size=1, tcp_nodelay=True)
        self.goal_sub = rospy.Subscriber("/move_base_simple/goal", PoseStamped, self.callback_set_goal, queue_size=1)
        self.goal_3d_sub = rospy.Subscriber(
            "/yopo/goal_3d", PoseStamped, self.callback_set_goal_3d, queue_size=1)
        if self.in_channels >= 2 and self.config.get('mask_topic'):
            # synchronize depth + mask
            depth_sub = message_filters.Subscriber(self.config['depth_topic'], Image, queue_size=1, tcp_nodelay=True)
            mask_sub = message_filters.Subscriber(self.config['mask_topic'], Image, queue_size=1, tcp_nodelay=True)
            self.sync = message_filters.ApproximateTimeSynchronizer([depth_sub, mask_sub], queue_size=2, slop=0.05)
            self.sync.registerCallback(self.callback_depth_mask)
        else:
            self.depth_sub = rospy.Subscriber(self.config['depth_topic'], Image, self.callback_depth, queue_size=1, tcp_nodelay=True)
        # ros timer
        rospy.sleep(1.0)  # wait connection...
        self.timer_ctrl = rospy.Timer(rospy.Duration(self.ctrl_dt), self.control_pub)
        print("YOPO Net Node Ready!")
        rospy.spin()

    def callback_set_goal(self, data):
        self.goal = np.asarray([data.pose.position.x, data.pose.position.y, self.fixed_height])
        self.arrive = False
        print(f"New Goal: ({data.pose.position.x:.1f}, {data.pose.position.y:.1f})")

    def callback_set_goal_3d(self, data):
        """Move the existing fixed-height plane to the requested RViz altitude."""
        self.fixed_height = float(data.pose.position.z)
        self.goal = np.asarray([
            data.pose.position.x,
            data.pose.position.y,
            self.fixed_height,
        ])
        self.arrive = False
        print(
            f"New 3D Goal: ({self.goal[0]:.1f}, {self.goal[1]:.1f}, "
            f"{self.goal[2]:.1f}); active height plane={self.fixed_height:.1f} m"
        )

    # the first frame
    def callback_odometry(self, data):
        self.odom = data
        if not self.desire_init:
            self.desire_pos = np.array((self.odom.pose.pose.position.x, self.odom.pose.pose.position.y, self.odom.pose.pose.position.z))
            self.desire_vel = np.array((self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y, self.odom.twist.twist.linear.z))
            self.desire_acc = np.array((0.0, 0.0, 0.0))
            ypr = R.from_quat([self.odom.pose.pose.orientation.x, self.odom.pose.pose.orientation.y,
                               self.odom.pose.pose.orientation.z, self.odom.pose.pose.orientation.w]).as_euler('ZYX', degrees=False)
            self.last_yaw = ypr[0]
            if self.initial_yaw is None:   # 只在第一帧里程计捕获初始 yaw
                self.initial_yaw = ypr[0]
        self.odom_init = True
        self.update_flight_path(data)

        pos = np.array((self.odom.pose.pose.position.x, self.odom.pose.pose.position.y, self.odom.pose.pose.position.z))
        self.goal_distance_m = float(np.linalg.norm(pos - self.goal))
        # 原版 YOPO 到达判定：只比较当前位置与目标点的三维距离。
        # 不附加速度阈值、停留时间或无进展检测；进入阈值后立即置 arrive。
        if self.goal_distance_m < self.arrival_distance_m and not self.arrive:
            rospy.loginfo(
                "Arrive! goal distance %.2f m < arrival distance %.2f m",
                self.goal_distance_m,
                self.arrival_distance_m,
            )
            self.arrive = True
        self.publish_flight_status(data)

    def update_flight_path(self, odom):
        stamp = odom.header.stamp.to_sec() or rospy.get_time()
        if (
            self.last_path_sample_time is None
            or stamp - self.last_path_sample_time >= self.path_sample_period_s
            or stamp < self.last_path_sample_time
        ):
            pose = PoseStamped()
            pose.header = copy.deepcopy(odom.header)
            pose.header.frame_id = odom.header.frame_id or "world"
            pose.pose = copy.deepcopy(odom.pose.pose)
            self.path_poses.append(pose)
            self.last_path_sample_time = stamp

        if (
            self.last_path_publish_time is None
            or stamp - self.last_path_publish_time >= self.path_publish_period_s
            or stamp < self.last_path_publish_time
        ):
            path = Path()
            path.header.stamp = odom.header.stamp
            path.header.frame_id = odom.header.frame_id or "world"
            path.poses = list(self.path_poses)
            self.flight_path_pub.publish(path)
            self.last_path_publish_time = stamp

    def publish_flight_status(self, odom):
        now = rospy.Time.now()
        if (self.last_flight_status_time != rospy.Time(0)
                and (now - self.last_flight_status_time).to_sec() < 0.1):
            return
        self.last_flight_status_time = now

        pos = odom.pose.pose.position
        vel = np.array([
            odom.twist.twist.linear.x,
            odom.twist.twist.linear.y,
            odom.twist.twist.linear.z,
        ])
        acc = self.desire_acc if self.desire_acc is not None else np.zeros(3)
        body_rotation = R.from_quat([
            odom.pose.pose.orientation.x,
            odom.pose.pose.orientation.y,
            odom.pose.pose.orientation.z,
            odom.pose.pose.orientation.w,
        ])
        ypr_deg = body_rotation.as_euler('ZYX', degrees=True)
        tilt_deg = total_tilt_deg(body_rotation)
        runtime_rates = self.rate_gate.snapshot()
        depth_rate_ready = runtime_rates["total_depth_inputs"] >= 10
        depth_rate_error_ratio = (
            abs(runtime_rates["depth_input_hz"] - self.expected_depth_fps)
            / self.expected_depth_fps
            if depth_rate_ready
            else 0.0
        )
        depth_rate_ok = (
            not depth_rate_ready
            or depth_rate_error_ratio <= self.depth_rate_tolerance_ratio
        )

        status = DiagnosticStatus()
        status.level = (
            DiagnosticStatus.WARN
            if not depth_rate_ok
            else DiagnosticStatus.OK
        )
        status.name = "YOPO Flight Status"
        status.message = (
            "Depth rate outside expected +/-10%"
            if not depth_rate_ok
            else ("ARRIVED" if self.arrive else "CRUISE")
        )
        status.hardware_id = ""
        status.values = [
            KeyValue(key="speed_mps", value=f"{np.linalg.norm(vel):.6f}"),
            KeyValue(
                key="cruise_target_mps",
                value=f"{self.cruise_target_mps:.6f}",
            ),
            KeyValue(
                key="planning_velocity_cap_mps",
                value=f"{self.lattice_primitive.vel_max:.6f}",
            ),
            # Legacy alias retained for existing diagnostic consumers.
            KeyValue(key="speed_limit_mps", value=f"{self.lattice_primitive.vel_max:.6f}"),
            KeyValue(key="acceleration_mps2", value=f"{np.linalg.norm(acc):.6f}"),
            KeyValue(key="acceleration_limit_mps2", value=f"{self.lattice_primitive.acc_max:.6f}"),
            KeyValue(
                key="planning_acceleration_scale_mps2",
                value=f"{self.lattice_primitive.acc_max:.6f}",
            ),
            KeyValue(
                key="controller_acceleration_hard_cap_mps2",
                value=f"{self.controller_accel_hard_cap_mps2:.6f}",
            ),
            KeyValue(
                key="controller_max_tilt_deg",
                value=f"{self.controller_max_tilt_deg:.6f}",
            ),
            KeyValue(
                key="goal_distance_m",
                value=f"{self.goal_distance_m:.6f}",
            ),
            KeyValue(
                key="arrival_distance_m",
                value=f"{self.arrival_distance_m:.6f}",
            ),
            KeyValue(key="roll_deg", value=f"{ypr_deg[2]:.6f}"),
            KeyValue(key="pitch_deg", value=f"{ypr_deg[1]:.6f}"),
            KeyValue(key="yaw_deg", value=f"{ypr_deg[0]:.6f}"),
            KeyValue(key="tilt_deg", value=f"{tilt_deg:.6f}"),
            KeyValue(key="altitude_m", value=f"{pos.z:.6f}"),
            KeyValue(key="target_altitude_m", value=f"{self.fixed_height:.6f}"),
            KeyValue(key="leveled_depth", value=str(int(self.use_leveled_depth))),
            KeyValue(
                key="planning_horizon_m",
                value=f"{2.0 * self.lattice_primitive.radio_range:.6f}",
            ),
            KeyValue(key="depth_max_m", value=f"{self.max_dis:.6f}"),
            KeyValue(key="trajectory_time_s", value=f"{self.traj_time:.6f}"),
            KeyValue(
                key="candidate_id_network",
                value=str(self.last_action_id),
            ),
            KeyValue(
                key="candidate_count",
                value=str(self.lattice_primitive.traj_num),
            ),
            KeyValue(
                key="valid_depth_pct",
                value=f"{100.0 * self.depth_valid_ratio:.6f}",
            ),
            KeyValue(
                key="depth_input_hz",
                value=f"{runtime_rates['depth_input_hz']:.6f}",
            ),
            KeyValue(
                key="expected_depth_hz",
                value=f"{self.expected_depth_fps:.6f}",
            ),
            KeyValue(
                key="depth_rate_ok",
                value=str(int(depth_rate_ok)),
            ),
            KeyValue(
                key="runtime_mode",
                value=self.runtime_mode,
            ),
            KeyValue(
                key="replan_hz",
                value=f"{runtime_rates['replan_hz']:.6f}",
            ),
            KeyValue(
                key="p95_depth_interval_ms",
                value=f"{runtime_rates['p95_depth_interval_ms']:.6f}",
            ),
            KeyValue(
                key="dropped_depth_pct",
                value=f"{runtime_rates['dropped_depth_pct']:.6f}",
            ),
            KeyValue(
                key="depth_age_ms",
                value=f"{self.last_depth_age_ms:.6f}",
            ),
            KeyValue(
                key="depth_mask_threshold",
                value=str(self.mask_valid_threshold),
            ),
            KeyValue(
                key="depth_mask_value_min",
                value=str(self.mask_value_min),
            ),
            KeyValue(
                key="depth_mask_value_max",
                value=str(self.mask_value_max),
            ),
            KeyValue(
                key="inference_backend",
                value="TensorRT" if self.use_trt else "PyTorch",
            ),
            KeyValue(key="inference_ms", value=f"{self.last_inference_ms:.6f}"),
            KeyValue(key="total_ms", value=f"{self.last_total_ms:.6f}"),
        ]

        message = DiagnosticArray()
        message.header.stamp = (
            odom.header.stamp if odom.header.stamp != rospy.Time(0) else now
        )
        message.status = [status]
        self.flight_status_pub.publish(message)

    def process_odom(self):
        # Rwb -> Rwc -> Rcw
        body_rotation = R.from_quat([
            self.odom.pose.pose.orientation.x,
            self.odom.pose.pose.orientation.y,
            self.odom.pose.pose.orientation.z,
            self.odom.pose.pose.orientation.w,
        ])
        if self.use_leveled_depth:
            yaw = body_rotation.as_euler('ZYX', degrees=False)[0]
            Rotation_wb = R.from_euler('Z', yaw, degrees=False).as_matrix()
        else:
            Rotation_wb = body_rotation.as_matrix()
        self.Rotation_wc = np.dot(Rotation_wb, self.Rotation_bc)
        Rotation_cw = self.Rotation_wc.T

        # vel and acc
        vel_w = self.desire_vel if self.plan_from_reference else np.array([self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y, self.odom.twist.twist.linear.z])
        vel_c = np.dot(Rotation_cw, vel_w)
        acc_w = self.desire_acc
        acc_c = np.dot(Rotation_cw, acc_w)

        # goal_dir
        goal_w = self.goal - self.desire_pos
        goal_c = np.dot(Rotation_cw, goal_w)

        obs = np.concatenate((vel_c, acc_c, goal_c), axis=0).astype(np.float32)
        obs_norm = self.state_transform.normalize_obs(torch.from_numpy(obs[None, :]))
        return obs_norm

    def _decode_depth_msg(self, data):
        if data.encoding == "32FC1":    # Simulator, meter
            depth = np.frombuffer(data.data, dtype=np.float32).reshape(data.height, data.width)
        elif data.encoding == "16UC1":  # RealSense / Omni-D, millimeter
            depth = np.frombuffer(data.data, dtype=np.uint16).reshape(data.height, data.width).astype(np.float32) / 1000.0
        else:
            raise ValueError(f"Unsupported depth encoding: {data.encoding}. Expected '32FC1' or '16UC1'.")
        return depth

    def _preprocess_depth(self, depth_raw, mask_raw=None):
        """Normalize depth to [0,1], compute validity mask, return (1, C, H, W) tensor data."""
        if depth_raw.shape[0] != self.height or depth_raw.shape[1] != self.width:
            depth_raw = cv2.resize(depth_raw, (self.width, self.height), interpolation=cv2.INTER_NEAREST)
            if mask_raw is not None:
                mask_raw = cv2.resize(mask_raw, (self.width, self.height), interpolation=cv2.INTER_NEAREST)

        raw_finite = np.isfinite(depth_raw)
        depth = np.minimum(
            np.where(raw_finite, depth_raw, np.nan), self.max_dis
        ) / self.max_dis
        valid = valid_depth_mask(
            depth,
            mask_raw,
            threshold=self.mask_valid_threshold,
            minimum_depth=self.min_dis / self.max_dis,
        )
        self.depth_valid_ratio = float(valid.mean())
        depth = fill_invalid_depth(depth, valid, mode="valid_mean")

        if self.in_channels >= 2:
            stacked = np.stack([depth, valid.astype(np.float32)], axis=0)  # (2, H, W)
        else:
            stacked = depth[np.newaxis, ...]  # (1, H, W)
        return stacked.reshape(1, self.in_channels, self.height, self.width)

    @torch.inference_mode()
    def callback_depth(self, data):
        if not self.odom_init: return
        if self.arrive:
            return
        if not self.rate_gate.try_begin(time.monotonic()):
            return
        time0 = time.time()
        self.last_depth_age_ms = max(
            0.0, 1000.0 * (rospy.Time.now() - data.header.stamp).to_sec()
        ) if data.header.stamp != rospy.Time(0) else 0.0
        try:
            depth_raw = self._decode_depth_msg(data)
            depth = self._preprocess_depth(depth_raw, mask_raw=None)
            self._run_inference(depth, time0)
        finally:
            self.rate_gate.finish()

    @torch.inference_mode()
    def callback_depth_mask(self, depth_msg, mask_msg):
        if not self.odom_init: return
        if self.arrive:
            return
        if not self.rate_gate.try_begin(time.monotonic()):
            return
        time0 = time.time()
        self.last_depth_age_ms = max(
            0.0, 1000.0 * (rospy.Time.now() - depth_msg.header.stamp).to_sec()
        ) if depth_msg.header.stamp != rospy.Time(0) else 0.0
        try:
            depth_raw = self._decode_depth_msg(depth_msg)
            if mask_msg.encoding in ("mono8", "8UC1"):
                mask_raw = np.frombuffer(mask_msg.data, dtype=np.uint8).reshape(mask_msg.height, mask_msg.width)
            else:
                raise ValueError(f"Unsupported mask encoding: {mask_msg.encoding}. Expected 'mono8' or '8UC1'.")
            depth = self._preprocess_depth(depth_raw, mask_raw=mask_raw)
            self._run_inference(depth, time0)
        finally:
            self.rate_gate.finish()

    def _run_inference(self, depth, time0):
        # 2. YOPO Network Inference
        # input prepare
        time1 = time.time()
        depth_input = torch.from_numpy(depth).to(self.device, non_blocking=True)  # (non_blocking: copying speed 3x)
        obs_norm = self.process_odom().to(self.device, non_blocking=True)
        obs_input = self.state_transform.prepare_input(obs_norm)
        # torch.cuda.synchronize()

        time2 = time.time()
        # Forward (TensorRT: inference speed increased by 5x)
        endstate_pred, score_pred = self.policy(depth_input, obs_input)
        endstate_pred, score_pred = endstate_pred.cpu().numpy(), score_pred.cpu().numpy()
        time3 = time.time()

        # 3. Post-Processing
        # Replacing PyTorch operation on CUDA with NumPy operation on CPU (speed increased by 10x)
        selected_candidate_id = int(np.argmin(score_pred.reshape(-1)))
        endstate, score = self.process_output(
            endstate_pred, score_pred, return_all_preds=self.visualize)
        # Vectorization: transform the prediction(P V A in body frame) to the world frame with the attitude (without the position)
        endstate_c = endstate.reshape(-1, 3, 3).transpose(0, 2, 1)  # [N, 9] -> [N, 3, 3] -> [px vx ax, py vy ay, pz vz az]
        endstate_w = np.matmul(self.Rotation_wc, endstate_c)
        start_pos = self.desire_pos if self.plan_from_reference else np.array((self.odom.pose.pose.position.x, self.odom.pose.pose.position.y, self.odom.pose.pose.position.z))
        start_vel = self.desire_vel if self.plan_from_reference else np.array((self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y, self.odom.twist.twist.linear.z))
        endstate_w[:, 2, 0] = self.fixed_height - start_pos[2]

        action_id = selected_candidate_id if self.visualize else 0
        # Always report the original zero-based network-output candidate ID.
        # In non-visual mode process_output returns only the selected trajectory,
        # so action_id is 0 there even though the network candidate is not.
        self.last_action_id = selected_candidate_id
        with self.lock:  # Python3.8: threads are scheduled using time slices, add the lock to ensure safety
            self.optimal_poly_x = Poly5Solver(start_pos[0], start_vel[0], self.desire_acc[0], endstate_w[action_id, 0, 0] + start_pos[0],
                                              endstate_w[action_id, 0, 1], endstate_w[action_id, 0, 2], self.traj_time)
            self.optimal_poly_y = Poly5Solver(start_pos[1], start_vel[1], self.desire_acc[1], endstate_w[action_id, 1, 0] + start_pos[1],
                                              endstate_w[action_id, 1, 1], endstate_w[action_id, 1, 2], self.traj_time)
            self.optimal_poly_z = Poly5Solver(start_pos[2], start_vel[2], self.desire_acc[2], endstate_w[action_id, 2, 0] + start_pos[2],
                                              endstate_w[action_id, 2, 1], endstate_w[action_id, 2, 2], self.traj_time)
            self.ctrl_time = 0.0
        time4 = time.time()
        self.visualize_trajectory(score_pred, endstate_w)
        time5 = time.time()

        self.last_inference_ms = 1000.0 * (time3 - time2)
        self.last_total_ms = 1000.0 * (time5 - time0)
        self.print_time(time0, time1, time2, time3, time4, time5)

    def control_pub(self, _timer):
        if self.ctrl_time is None or self.ctrl_time > self.traj_time:
            return
        if self.arrive and self.last_control_msg is not None:
            # 恢复原 YOPO_360 对官方原版到达逻辑的集成方式：
            # 到达后停止生成新轨迹，并持续发布最后一个参考状态；
            # EMPTY 标志使当前 SO3 控制器转入位置保持分支。
            self.desire_init = False
            self.last_control_msg.header.stamp = rospy.Time.now()
            self.last_control_msg.trajectory_flag = (
                self.last_control_msg.TRAJECTORY_STATUS_EMPTY
            )
            self.ctrl_pub.publish(self.last_control_msg)
            return

        with self.lock:  # Python3.8: threads are scheduled using time slices, add the lock to ensure safety and publish frequency
            self.ctrl_time += self.ctrl_dt
            control_msg = PositionCommand()
            control_msg.header.stamp = rospy.Time.now()
            control_msg.trajectory_flag = control_msg.TRAJECTORY_STATUS_READY
            control_msg.position.x = self.optimal_poly_x.get_position(self.ctrl_time)
            control_msg.position.y = self.optimal_poly_y.get_position(self.ctrl_time)
            control_msg.position.z = self.optimal_poly_z.get_position(self.ctrl_time)
            control_msg.velocity.x = self.optimal_poly_x.get_velocity(self.ctrl_time)
            control_msg.velocity.y = self.optimal_poly_y.get_velocity(self.ctrl_time)
            control_msg.velocity.z = self.optimal_poly_z.get_velocity(self.ctrl_time)
            commanded_acceleration = np.array([
                self.optimal_poly_x.get_acceleration(self.ctrl_time),
                self.optimal_poly_y.get_acceleration(self.ctrl_time),
                self.optimal_poly_z.get_acceleration(self.ctrl_time),
            ])
            commanded_acceleration_norm = np.linalg.norm(
                commanded_acceleration
            )
            if not np.isfinite(commanded_acceleration_norm):
                rospy.logerr_throttle(
                    1.0,
                    "Non-finite planner acceleration rejected; commanding zero",
                )
                commanded_acceleration = np.zeros(3)
            elif (
                commanded_acceleration_norm
                > self.controller_accel_hard_cap_mps2
            ):
                commanded_acceleration *= (
                    self.controller_accel_hard_cap_mps2
                    / commanded_acceleration_norm
                )
            control_msg.acceleration.x = commanded_acceleration[0]
            control_msg.acceleration.y = commanded_acceleration[1]
            control_msg.acceleration.z = commanded_acceleration[2]
            self.desire_pos = np.array([control_msg.position.x, control_msg.position.y, control_msg.position.z])
            self.desire_vel = np.array([control_msg.velocity.x, control_msg.velocity.y, control_msg.velocity.z])
            self.desire_acc = np.array([control_msg.acceleration.x, control_msg.acceleration.y, control_msg.acceleration.z])
            if self.lock_yaw:
                # ERP / 360°: yaw is decoupled from avoidance; hold the initial yaw (captured once).
                control_msg.yaw = self.initial_yaw
                control_msg.yaw_dot = 0.0
            else:
                goal_dir = self.goal - self.desire_pos
                yaw, yaw_dot = calculate_yaw(self.desire_vel, goal_dir, self.last_yaw, self.ctrl_dt)
                self.last_yaw = yaw
                control_msg.yaw = yaw
                control_msg.yaw_dot = yaw_dot
            self.desire_init = True
            self.last_control_msg = control_msg
            self.ctrl_pub.publish(control_msg)

    def process_output(self, endstate_pred, score_pred, return_all_preds=False):
        endstate_pred = endstate_pred.reshape(9, self.lattice_primitive.traj_num).T
        score_pred = score_pred.reshape(self.lattice_primitive.traj_num)

        if not return_all_preds:
            action_id = np.argmin(score_pred)
            lattice_id = self.lattice_primitive.traj_num - 1 - action_id
            endstate = self.state_transform.pred_to_endstate_cpu(endstate_pred[action_id, :][np.newaxis, :], lattice_id)
            score = score_pred[action_id]
        else:
            score = score_pred
            endstate = self.state_transform.pred_to_endstate_cpu(endstate_pred, torch.arange(self.lattice_primitive.traj_num-1, -1, -1))

        return endstate, score

    def visualize_trajectory(self, pred_score, pred_endstate):
        dt = self.traj_time / 20.0
        start_pos = self.desire_pos if self.plan_from_reference else np.array((self.odom.pose.pose.position.x, self.odom.pose.pose.position.y, self.odom.pose.pose.position.z))
        start_vel = self.desire_vel if self.plan_from_reference else np.array((self.odom.twist.twist.linear.x, self.odom.twist.twist.linear.y, self.odom.twist.twist.linear.z))
        # best predicted trajectory
        if self.best_traj_pub.get_num_connections() > 0:
            t_values = np.arange(0, self.traj_time, dt)
            points_array = np.stack((
                self.optimal_poly_x.get_position(t_values),
                self.optimal_poly_y.get_position(t_values),
                self.optimal_poly_z.get_position(t_values)
            ), axis=-1)
            header = std_msgs.msg.Header()
            header.stamp = rospy.Time.now()
            header.frame_id = 'world'
            point_cloud_msg = point_cloud2.create_cloud_xyz32(header, points_array)
            self.best_traj_pub.publish(point_cloud_msg)
        # lattice primitive
        if self.visualize and self.lattice_traj_pub.get_num_connections() > 0:
            lattice_endstate = self.lattice_primitive.lattice_pos_node.cpu().numpy()
            lattice_endstate = np.dot(lattice_endstate, self.Rotation_wc.T)
            lattice_endstate[:, 2] = self.fixed_height - start_pos[2]
            zero_state = np.zeros_like(lattice_endstate)
            lattice_poly_x = Polys5Solver(start_pos[0], start_vel[0], self.desire_acc[0],
                                          lattice_endstate[:, 0] + start_pos[0], zero_state[:, 0], zero_state[:, 0], self.traj_time)
            lattice_poly_y = Polys5Solver(start_pos[1], start_vel[1], self.desire_acc[1],
                                          lattice_endstate[:, 1] + start_pos[1], zero_state[:, 1], zero_state[:, 1], self.traj_time)
            lattice_poly_z = Polys5Solver(start_pos[2], start_vel[2], self.desire_acc[2],
                                          lattice_endstate[:, 2] + start_pos[2], zero_state[:, 2], zero_state[:, 2], self.traj_time)
            t_values = np.arange(0, self.traj_time, dt)
            points_array = np.stack((
                lattice_poly_x.get_position(t_values),
                lattice_poly_y.get_position(t_values),
                lattice_poly_z.get_position(t_values)
            ), axis=-1)
            header = std_msgs.msg.Header()
            header.stamp = rospy.Time.now()
            header.frame_id = 'world'
            point_cloud_msg = point_cloud2.create_cloud_xyz32(header, points_array)
            self.lattice_traj_pub.publish(point_cloud_msg)
        # all predicted trajectories
        if self.visualize and self.all_trajs_pub.get_num_connections() > 0:
            pred_endstate = pred_endstate.copy()
            pred_endstate[:, 2, 0] = self.fixed_height - start_pos[2]
            all_poly_x = Polys5Solver(start_pos[0], start_vel[0], self.desire_acc[0],
                                      pred_endstate[:, 0, 0] + start_pos[0], pred_endstate[:, 0, 1], pred_endstate[:, 0, 2], self.traj_time)
            all_poly_y = Polys5Solver(start_pos[1], start_vel[1], self.desire_acc[1],
                                      pred_endstate[:, 1, 0] + start_pos[1], pred_endstate[:, 1, 1], pred_endstate[:, 1, 2], self.traj_time)
            all_poly_z = Polys5Solver(start_pos[2], start_vel[2], self.desire_acc[2],
                                      pred_endstate[:, 2, 0] + start_pos[2], pred_endstate[:, 2, 1], pred_endstate[:, 2, 2], self.traj_time)
            t_values = np.arange(0, self.traj_time, dt)
            points_array = np.stack((
                all_poly_x.get_position(t_values),
                all_poly_y.get_position(t_values),
                all_poly_z.get_position(t_values)
            ), axis=-1)
            scores = np.repeat(pred_score, t_values.size)
            points_array = np.column_stack((points_array, scores))
            header = std_msgs.msg.Header()
            header.stamp = rospy.Time.now()
            header.frame_id = 'world'
            fields = [PointField('x', 0, PointField.FLOAT32, 1), PointField('y', 4, PointField.FLOAT32, 1),
                      PointField('z', 8, PointField.FLOAT32, 1), PointField('intensity', 12, PointField.FLOAT32, 1)]
            point_cloud_msg = point_cloud2.create_cloud(header, fields, points_array)
            self.all_trajs_pub.publish(point_cloud_msg)

    def print_time(self, time0, time1, time2, time3, time4, time5):
        """
        Performance reference: PyTorch model should take < 5 ms; TensorRT model should take < 1 ms

        Notes:
        - Running program and enabling RViz under WSL greatly increase processing time, and Ubuntu does not have these issues
        - Even with queue_size=1, it may cause message accumulation and lag when processing time exceeds the image frequency
        """
        self.time_interpolation = self.time_interpolation + (time1 - time0)
        self.time_prepare = self.time_prepare + (time2 - time1)
        self.time_forward = self.time_forward + (time3 - time2)
        self.time_process = self.time_process + (time4 - time3)
        self.time_visualize = self.time_visualize + (time5 - time4)
        self.count = self.count + 1

        total_time = (time5 - time0) * 1000
        tolerance = 1000.0 / self.expected_depth_fps
        if total_time > tolerance:
            rospy.logwarn(f"Warn: Processing time {(time5 - time0) * 1000:.2f} ms exceeds {tolerance:.2f} ms, may cause message lag!")
            print(f"\033[34mCurrent Time Consuming:\033[0m "
                  f"depth-interpolation: \033[32m{1000 * (time1 - time0):.2f} ms\033[0m; "
                  f"data-prepare: \033[32m{1000 * (time2 - time1):.2f} ms\033[0m; "
                  f"network-inference: \033[32m{1000 * (time3 - time2):.2f} ms\033[0m; "
                  f"post-process: \033[32m{1000 * (time4 - time3):.2f} ms\033[0m; "
                  f"visualize-trajectory: \033[32m{1000 * (time5 - time4):.2f} ms\033[0m")
        if self.verbose or (total_time > tolerance):
            print(f"\033[34mAverage Time Consuming:\033[0m "
                  f"depth-interpolation: \033[32m{1000 * self.time_interpolation / self.count:.2f} ms\033[0m; "
                  f"data-prepare: \033[32m{1000 * self.time_prepare / self.count:.2f} ms\033[0m; "
                  f"network-inference: \033[32m{1000 * self.time_forward / self.count:.2f} ms\033[0m; "
                  f"post-process: \033[32m{1000 * self.time_process / self.count:.2f} ms\033[0m; "
                  f"visualize-trajectory: \033[32m{1000 * self.time_visualize / self.count:.2f} ms\033[0m")

    def warm_up(self):
        depth = torch.zeros((1, self.in_channels, self.height, self.width), dtype=torch.float32, device=self.device)
        obs = torch.zeros((1, 9), dtype=torch.float32, device=self.device)
        obs = self.state_transform.prepare_input(obs)
        endstate_pred, score_pred = self.policy(depth, obs)
        _ = self.state_transform.pred_to_endstate(endstate_pred)


def positive_finite_float(value):
    parsed = float(value)
    if not np.isfinite(parsed) or parsed <= 0:
        raise argparse.ArgumentTypeError(
            "value must be a positive finite number"
        )
    return parsed


def parser():
    parser = argparse.ArgumentParser()
    parser.add_argument("--use_tensorrt", type=int, default=0, help="use tensorrt or not")
    parser.add_argument("--trial", type=int, default=55, help="trial number")
    parser.add_argument("--epoch", type=int, default=10, help="epoch number")
    parser.add_argument("--leveled_depth", type=int, choices=(0, 1), default=1,
                        help="depth is gravity-leveled; default: 1 (enabled)")
    parser.add_argument(
        "--runtime-mode",
        choices=("simulator", "real"),
        default="simulator",
        help="select topic defaults and expected depth rate (default: simulator)",
    )
    parser.add_argument(
        "--expected-depth-fps",
        type=int,
        choices=(15, 33, 50),
        default=None,
        help="expected input rate; defaults to 33 in simulator mode and 15 in real mode",
    )
    parser.add_argument(
        "--odom-topic",
        default=None,
        help="odometry topic; defaults to /sim/odom or /vins_estimator/imu_propagate",
    )
    parser.add_argument("--depth-topic", default="/depth_image")
    parser.add_argument("--mask-topic", default="/depth_mask")
    parser.add_argument("--ctrl-topic", default="/so3_control/pos_cmd")
    parser.add_argument(
        "--control-rate-hz",
        type=positive_finite_float,
        default=200.0,
        help="trajectory command publish rate in Hz (default: 200)",
    )
    parser.add_argument(
        "--visualize",
        type=int,
        choices=(0, 1),
        default=None,
        help="publish all candidate visualizations; defaults to 1 in sim and 0 on real hardware",
    )
    return parser


def resolve_runtime_settings(args):
    """Resolve environment-specific defaults without touching ROS state."""
    expected_depth_fps = (
        args.expected_depth_fps
        if args.expected_depth_fps is not None
        else (15 if args.runtime_mode == "real" else 33)
    )
    odom_topic = args.odom_topic or (
        "/vins_estimator/imu_propagate"
        if args.runtime_mode == "real"
        else "/sim/odom"
    )
    visualize = (
        bool(args.visualize)
        if args.visualize is not None
        else args.runtime_mode == "simulator"
    )
    return expected_depth_fps, odom_topic, visualize


if __name__ == "__main__":
    args = parser().parse_args()
    expected_depth_fps, odom_topic, visualize = resolve_runtime_settings(args)
    base_dir = os.path.dirname(os.path.abspath(__file__))
    weight = "yopo_trt.pth" if args.use_tensorrt else base_dir + "/saved/YOPO_{}/epoch{}.pth".format(args.trial, args.epoch)
    print("load weight from:", weight)

    settings = {'use_tensorrt': args.use_tensorrt,
                'use_leveled_depth': bool(args.leveled_depth),
                'runtime_mode': args.runtime_mode,
                'expected_depth_fps': expected_depth_fps,
                'goal': [0, 0, cfg["fixed_height"]],       # 初始目标点 (0,0,0.8): 起飞后原地悬停, 等遥控器给目标
                'pitch_angle_deg': -0,   # 相机俯仰角(仰为负)；ERP 全景应保持 0
                'odom_topic': odom_topic,                    # NWU 里程计话题
                'depth_topic': args.depth_topic,             # ERP 深度图话题
                'mask_topic': args.mask_topic,               # ERP 有效区 mask (mono8, 0/255)
                'ctrl_topic': args.ctrl_topic,               # 控制器话题
                'control_rate_hz': args.control_rate_hz,     # 轨迹插值与控制指令发布频率
                'plan_from_reference': False,   # 从参考状态规划？位置控制器: True, 神经网络直接控制: False
                'lock_yaw': True,               # ERP 全景下 yaw 与避障解耦, 默认锁定为初始 yaw
                'verbose': False,               # 打印耗时？
                'visualize': visualize           # 实机默认关闭全部候选轨迹可视化
                }
    print(
        f"runtime mode: {args.runtime_mode}; expected depth/replan rate: "
        f"{expected_depth_fps} Hz; control command rate: "
        f"{args.control_rate_hz:g} Hz; odometry: {odom_topic}"
    )
    YopoNet(settings, weight)
