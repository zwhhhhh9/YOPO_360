#!/usr/bin/env python3
"""Collect reproducible closed-loop YOPO metrics from ROS topics.

The simulator lidar returns hit points in the sensor-local frame even though
the message currently says ``odom``.  Transform hits with the latest odometry
and exclude the ground layer before computing obstacle clearance.
"""

import argparse
import json
import math
import signal
import threading
from pathlib import Path

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as point_cloud2
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped
from nav_msgs.msg import Odometry
from sensor_msgs.msg import PointCloud2


def percentile(values, q):
    return float(np.percentile(values, q)) if values else None


class EvaluationMonitor:
    def __init__(self, args):
        self.args = args
        self.lock = threading.Lock()
        self.odom = []
        self.clearances = []
        self.corridor_obstacles = []
        self.diagnostics = []
        self.latest_pose = None
        self.goal_command_time = None
        self.shutdown_requested = False
        rospy.Subscriber("/sim/odom", Odometry, self.odom_callback, queue_size=200)
        rospy.Subscriber("/lidar_points", PointCloud2, self.lidar_callback, queue_size=2)
        rospy.Subscriber(
            "/yopo_net/flight_status",
            DiagnosticArray,
            self.diagnostic_callback,
            queue_size=20,
        )
        rospy.Subscriber("/yopo/goal_3d", PoseStamped, self.goal_callback, queue_size=1)

    def goal_callback(self, _msg):
        self.goal_command_time = rospy.get_time()

    def odom_callback(self, msg):
        stamp = msg.header.stamp.to_sec() or rospy.get_time()
        pos = msg.pose.pose.position
        vel = msg.twist.twist.linear
        with self.lock:
            quat = msg.pose.pose.orientation
            # Total body tilt is the angle between body-up and world-up.
            # It remains meaningful near yaw wrap-around, unlike combining
            # Euler roll and pitch.
            body_up_dot_world_up = 1.0 - 2.0 * (
                quat.x * quat.x + quat.y * quat.y
            )
            tilt_deg = math.degrees(
                math.acos(float(np.clip(body_up_dot_world_up, -1.0, 1.0)))
            )
            self.latest_pose = (
                np.array([pos.x, pos.y, pos.z], dtype=np.float64),
                np.array([quat.x, quat.y, quat.z, quat.w], dtype=np.float64),
            )
            self.odom.append(
                (
                    stamp,
                    np.array([pos.x, pos.y, pos.z], dtype=np.float64),
                    np.array([vel.x, vel.y, vel.z], dtype=np.float64),
                    tilt_deg,
                )
            )

    def lidar_callback(self, msg):
        with self.lock:
            pose = self.latest_pose
        if pose is None:
            return
        position, quaternion = pose
        x, y, z, w = quaternion
        rotation = np.array(
            [
                [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
            ],
            dtype=np.float64,
        )
        nearest = math.inf
        nearest_goal_corridor = math.inf
        goal = np.asarray(self.args.goal, dtype=np.float64)
        goal_delta_xy = goal[:2] - position[:2]
        goal_norm_xy = np.linalg.norm(goal_delta_xy)
        goal_direction_xy = (
            goal_delta_xy / goal_norm_xy
            if goal_norm_xy > 1e-6
            else np.array([1.0, 0.0], dtype=np.float64)
        )
        for point_x, point_y, point_z in point_cloud2.read_points(
            msg, field_names=("x", "y", "z"), skip_nans=True
        ):
            point_local = np.array(
                [point_x, point_y, point_z], dtype=np.float64
            )
            point_world = rotation @ point_local + position
            if point_world[2] <= self.args.ground_exclusion_height_m:
                continue
            nearest = min(nearest, float(np.linalg.norm(point_local)))
            relative_xy = point_world[:2] - position[:2]
            along_goal = float(np.dot(relative_xy, goal_direction_xy))
            lateral_xy = relative_xy - along_goal * goal_direction_xy
            if (
                along_goal > 0.0
                and np.linalg.norm(lateral_xy)
                <= self.args.goal_corridor_half_width_m
            ):
                nearest_goal_corridor = min(
                    nearest_goal_corridor, float(np.linalg.norm(point_local))
                )
        if math.isfinite(nearest):
            with self.lock:
                self.clearances.append((msg.header.stamp.to_sec(), nearest))
                if math.isfinite(nearest_goal_corridor):
                    self.corridor_obstacles.append(
                        (msg.header.stamp.to_sec(), nearest_goal_corridor)
                    )

    def diagnostic_callback(self, msg):
        if not msg.status:
            return
        values = {item.key: item.value for item in msg.status[0].values}
        stamp = msg.header.stamp.to_sec() or rospy.get_time()
        with self.lock:
            self.diagnostics.append((stamp, values))

    def finish(self):
        with self.lock:
            odom = list(self.odom)
            clearances = list(self.clearances)
            corridor_obstacles = list(self.corridor_obstacles)
            diagnostics = list(self.diagnostics)
        if self.goal_command_time is None:
            raise RuntimeError("goal command was not observed")
        odom = [row for row in odom if row[0] >= self.goal_command_time]
        airborne = [
            row for row in odom
            if row[1][2] >= self.args.minimum_evaluation_altitude_m
        ]
        if not airborne:
            raise RuntimeError(
                "vehicle never reached the minimum evaluation altitude "
                f"{self.args.minimum_evaluation_altitude_m:.3f} m"
            )
        evaluation_start_time = airborne[0][0]
        odom = [row for row in odom if row[0] >= evaluation_start_time]
        diagnostics = [
            row for row in diagnostics if row[0] >= evaluation_start_time
        ]
        if len(odom) < 2:
            raise RuntimeError(f"insufficient odometry samples: {len(odom)}")

        times = np.asarray([row[0] for row in odom])
        positions = np.stack([row[1] for row in odom])
        velocities = np.stack([row[2] for row in odom])
        tilts_deg = np.asarray([row[3] for row in odom])
        speeds = np.linalg.norm(velocities, axis=1)
        elapsed = times - times[0]
        goal = np.asarray(self.args.goal, dtype=np.float64)
        goal_distances = np.linalg.norm(positions - goal[None, :], axis=1)
        steady = (elapsed >= self.args.steady_start_s) & (
            goal_distances > self.args.steady_goal_margin_m
        )

        dt = np.diff(times)
        usable = dt > 1e-4
        acceleration_vectors = (
            np.diff(velocities, axis=0)[usable] / dt[usable, None]
        )
        accelerations = np.linalg.norm(acceleration_vectors, axis=1)
        acceleration_times = times[1:][usable]
        if len(accelerations) >= 2:
            acc_dt = np.diff(acceleration_times)
            jerk_usable = acc_dt > 1e-4
            jerk_vectors = (
                np.diff(acceleration_vectors, axis=0)[jerk_usable]
                / acc_dt[jerk_usable, None]
            )
            jerks = np.linalg.norm(jerk_vectors, axis=1)
        else:
            jerks = np.asarray([])

        # Ignore lidar frames captured during the post-goal climb.  Collision
        # evaluation begins only after the vehicle is airborne.
        clearances = [
            item for item in clearances if item[0] >= evaluation_start_time
        ]
        corridor_obstacles = [
            item for item in corridor_obstacles
            if item[0] >= evaluation_start_time
        ]
        clearance_values = [item[1] for item in clearances]
        minimum_center_to_obstacle = (
            min(clearance_values) if clearance_values else None
        )
        minimum_surface_clearance = (
            minimum_center_to_obstacle - self.args.vehicle_radius_m
            if minimum_center_to_obstacle is not None else None
        )
        unsafe_clearances = [
            item for item in clearances
            if item[1] - self.args.vehicle_radius_m <= 0.0
        ]
        collision = (
            None
            if minimum_surface_clearance is None
            and self.args.scenario != "clear"
            else minimum_surface_clearance is not None
            and minimum_surface_clearance <= 0.0
        )

        inference_ms = []
        total_ms = []
        selected = []
        depth_valid = []
        desired_acc = []
        depth_input_hz = []
        replan_hz = []
        dropped_depth_pct = []
        depth_age_ms = []
        p95_depth_interval_ms = []
        configured_tilt_caps_deg = []
        for _diagnostic_stamp, values in diagnostics:
            for key, target in (
                ("inference_ms", inference_ms),
                ("total_ms", total_ms),
                ("valid_depth_pct", depth_valid),
                ("acceleration_mps2", desired_acc),
                ("depth_input_hz", depth_input_hz),
                ("replan_hz", replan_hz),
                ("dropped_depth_pct", dropped_depth_pct),
                ("depth_age_ms", depth_age_ms),
                ("p95_depth_interval_ms", p95_depth_interval_ms),
                ("controller_max_tilt_deg", configured_tilt_caps_deg),
            ):
                if key in values:
                    target.append(float(values[key]))
            if "candidate_id_network" in values:
                selected.append(int(values["candidate_id_network"]))

        # 提前绕行量化：当目标横向速度连续达到阈值，且直达目标的走廊内
        # 18 m 范围确有障碍时，记录动作开始时障碍物到无人机的距离。
        goal_delta_xy = goal[None, :2] - positions[:, :2]
        goal_norm_xy = np.linalg.norm(goal_delta_xy, axis=1)
        goal_direction_xy = goal_delta_xy / np.maximum(
            goal_norm_xy[:, None], 1e-6
        )
        along_goal_speed = np.sum(
            velocities[:, :2] * goal_direction_xy, axis=1
        )
        lateral_velocity = (
            velocities[:, :2]
            - along_goal_speed[:, None] * goal_direction_xy
        )
        lateral_speed = np.linalg.norm(lateral_velocity, axis=1)
        near_goal_mask = goal_distances <= 8.0
        near_goal_first_index = (
            int(np.flatnonzero(near_goal_mask)[0])
            if np.any(near_goal_mask)
            else None
        )
        near_goal_tail_span = None
        near_goal_progress = None
        near_goal_reversal_count = 0
        if near_goal_first_index is not None:
            near_distances = goal_distances[near_goal_first_index:]
            near_times = times[near_goal_first_index:]
            near_goal_progress = float(
                near_distances[0] - near_distances.min()
            )
            tail_start = near_times[-1] - 5.0
            tail_distances = near_distances[near_times >= tail_start]
            if len(tail_distances):
                near_goal_tail_span = float(
                    tail_distances.max() - tail_distances.min()
                )
            # 以0.2 s重采样并忽略小于0.1 m的变化，避免200 Hz里程计噪声
            # 被误计为“靠近/远离Goal”的方向反转。
            sample_times = np.arange(
                near_times[0], near_times[-1] + 1e-9, 0.2
            )
            sampled_distances = np.interp(
                sample_times, near_times, near_distances
            )
            changes = np.diff(sampled_distances)
            directions = np.sign(changes[np.abs(changes) >= 0.1])
            if len(directions) >= 2:
                near_goal_reversal_count = int(
                    np.sum(directions[1:] != directions[:-1])
                )
        corridor_times = np.asarray(
            [item[0] for item in corridor_obstacles], dtype=np.float64
        )
        corridor_distances = np.asarray(
            [item[1] for item in corridor_obstacles], dtype=np.float64
        )
        avoidance_onset_index = None
        avoidance_onset_obstacle_distance = None
        median_dt = (
            float(np.median(dt[usable])) if np.any(usable) else 0.01
        )
        required_samples = max(
            1,
            int(round(self.args.avoidance_sustain_s / max(median_dt, 1e-3))),
        )
        lateral_active = (
            (lateral_speed >= self.args.avoidance_lateral_speed_mps)
            & (speeds >= self.args.avoidance_min_speed_mps)
        )
        for index in range(0, len(times) - required_samples + 1):
            if not np.all(lateral_active[index:index + required_samples]):
                continue
            if not len(corridor_times):
                break
            corridor_index = int(
                np.searchsorted(corridor_times, times[index], side="right") - 1
            )
            if corridor_index < 0:
                continue
            if (
                times[index] - corridor_times[corridor_index]
                > self.args.corridor_sample_max_age_s
            ):
                continue
            obstacle_distance = corridor_distances[corridor_index]
            if obstacle_distance <= self.args.planning_horizon_m:
                avoidance_onset_index = index
                avoidance_onset_obstacle_distance = float(obstacle_distance)
                break

        switches = sum(a != b for a, b in zip(selected, selected[1:]))
        altitude_errors = np.abs(
            positions[:, 2] - self.args.target_altitude_m
        )
        result = {
            "scenario": self.args.scenario,
            "seed": self.args.seed,
            "duration_s": float(elapsed[-1]),
            "takeoff_to_evaluation_delay_s": float(
                evaluation_start_time - self.goal_command_time
            ),
            "goal_m": self.args.goal,
            "samples": len(odom),
            "goal_reached": bool(
                np.any(goal_distances <= self.args.goal_tolerance_m)
            ),
            "avoidance_onset_obstacle_distance_m": (
                avoidance_onset_obstacle_distance
            ),
            "avoidance_onset_time_s": (
                float(times[avoidance_onset_index] - evaluation_start_time)
                if avoidance_onset_index is not None
                else None
            ),
            "avoidance_onset_lateral_speed_mps": (
                float(lateral_speed[avoidance_onset_index])
                if avoidance_onset_index is not None
                else None
            ),
            "max_lateral_speed_to_goal_mps": float(lateral_speed.max()),
            "collision": collision,
            # Deprecated compatibility alias: this is a center-to-obstacle
            # distance, not the remaining gap outside the vehicle body.
            "minimum_clearance_m": minimum_center_to_obstacle,
            "minimum_center_to_obstacle_m": minimum_center_to_obstacle,
            "minimum_surface_clearance_m": minimum_surface_clearance,
            "unsafe_clearance_samples": len(unsafe_clearances),
            "first_unsafe_clearance_time_s": (
                float(unsafe_clearances[0][0] - self.goal_command_time)
                if unsafe_clearances else None
            ),
            "vehicle_radius_m": self.args.vehicle_radius_m,
            "final_goal_distance_m": float(goal_distances[-1]),
            "minimum_goal_distance_m": float(goal_distances.min()),
            "near_goal_progress_m": near_goal_progress,
            "near_goal_tail_span_5s_m": near_goal_tail_span,
            "near_goal_radial_reversal_count": near_goal_reversal_count,
            "travel_distance_m": float(
                np.linalg.norm(np.diff(positions, axis=0), axis=1).sum()
            ),
            "mean_speed_mps": float(speeds.mean()),
            "steady_samples": int(steady.sum()),
            "steady_mean_speed_mps": (
                float(speeds[steady].mean()) if steady.any() else None
            ),
            "steady_p50_speed_mps": (
                percentile(speeds[steady].tolist(), 50) if steady.any() else None
            ),
            "max_speed_mps": float(speeds.max()),
            "configured_controller_tilt_cap_deg": (
                configured_tilt_caps_deg[-1]
                if configured_tilt_caps_deg
                else None
            ),
            "max_actual_tilt_deg": float(tilts_deg.max()),
            "p95_actual_tilt_deg": percentile(tilts_deg.tolist(), 95),
            "time_above_45deg_s": float(
                np.sum(dt[tilts_deg[:-1] > 45.0])
            ),
            "minimum_altitude_m": float(positions[:, 2].min()),
            "maximum_altitude_m": float(positions[:, 2].max()),
            "p95_abs_altitude_error_m": percentile(
                altitude_errors.tolist(), 95
            ),
            "max_acceleration_mps2": (
                float(accelerations.max()) if len(accelerations) else None
            ),
            "p95_acceleration_mps2": percentile(accelerations.tolist(), 95),
            "max_jerk_mps3": float(jerks.max()) if len(jerks) else None,
            "p95_jerk_mps3": percentile(jerks.tolist(), 95),
            "p95_inference_ms": percentile(inference_ms, 95),
            "p95_total_ms": percentile(total_ms, 95),
            "mean_depth_input_hz": (
                float(np.mean(depth_input_hz)) if depth_input_hz else None
            ),
            "mean_replan_hz": (
                float(np.mean(replan_hz)) if replan_hz else None
            ),
            "max_dropped_depth_pct": (
                max(dropped_depth_pct) if dropped_depth_pct else None
            ),
            "p95_depth_age_ms": percentile(depth_age_ms, 95),
            "max_p95_depth_interval_ms": (
                max(p95_depth_interval_ms) if p95_depth_interval_ms else None
            ),
            "mean_valid_depth_pct": (
                float(np.mean(depth_valid)) if depth_valid else None
            ),
            "selected_primitive_last": selected[-1] if selected else None,
            "primitive_switch_count": switches,
            "max_commanded_acceleration_mps2": max(desired_acc) if desired_acc else None,
        }
        output = json.dumps(result, indent=2, sort_keys=True)
        Path(self.args.output).write_text(output + "\n", encoding="utf-8")
        print(output)


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", required=True)
    parser.add_argument("--scenario", required=True)
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--goal", type=float, nargs=3, default=(200.0, 0.0, 0.8))
    parser.add_argument("--vehicle-radius-m", type=float, default=0.6)
    parser.add_argument("--target-altitude-m", type=float, default=0.8)
    parser.add_argument("--goal-tolerance-m", type=float, default=4.0)
    parser.add_argument("--steady-start-s", type=float, default=2.0)
    parser.add_argument("--steady-goal-margin-m", type=float, default=36.0)
    parser.add_argument("--planning-horizon-m", type=float, default=18.0)
    parser.add_argument("--goal-corridor-half-width-m", type=float, default=1.2)
    parser.add_argument("--avoidance-lateral-speed-mps", type=float, default=1.0)
    parser.add_argument("--avoidance-min-speed-mps", type=float, default=5.0)
    parser.add_argument("--avoidance-sustain-s", type=float, default=0.25)
    parser.add_argument("--corridor-sample-max-age-s", type=float, default=0.20)
    parser.add_argument(
        "--minimum-evaluation-altitude-m", type=float, default=0.5
    )
    parser.add_argument(
        "--ground-exclusion-height-m", type=float, default=0.15
    )
    return parser.parse_args()


def main():
    args = parse_args()
    rospy.init_node("yopo_evaluation_monitor", anonymous=True, disable_signals=True)
    monitor = EvaluationMonitor(args)

    def request_shutdown(_signum, _frame):
        monitor.shutdown_requested = True
        rospy.signal_shutdown("evaluation complete")

    signal.signal(signal.SIGINT, request_shutdown)
    signal.signal(signal.SIGTERM, request_shutdown)
    rospy.spin()
    monitor.finish()


if __name__ == "__main__":
    main()
