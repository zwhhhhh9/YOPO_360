#!/usr/bin/env python3
"""Select a deterministic dense reachable or deliberately blocked ROS goal."""

import argparse
import json
from pathlib import Path

import numpy as np
import rospy
import sensor_msgs.point_cloud2 as point_cloud2
from nav_msgs.msg import Odometry
from scipy.spatial import cKDTree
from sensor_msgs.msg import PointCloud2


def parse_args():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--mode", choices=("reachable", "blocked"), required=True
    )
    parser.add_argument("--seed", type=int, required=True)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--goal-z", type=float, default=0.8)
    # The canonical random map is 60 x 60 m before mirrored tiling, so a
    # 20 m separation is long enough to exercise approach while still leaving
    # deterministic dense candidates inside the published base tile.
    parser.add_argument("--minimum-start-distance-m", type=float, default=20.0)
    parser.add_argument("--timeout-s", type=float, default=15.0)
    return parser.parse_args()


def read_map(timeout_s):
    message = rospy.wait_for_message(
        "/mock_map", PointCloud2, timeout=timeout_s
    )
    points = np.asarray(
        list(
            point_cloud2.read_points(
                message, field_names=("x", "y", "z"), skip_nans=True
            )
        ),
        dtype=np.float64,
    )
    if len(points) == 0:
        raise RuntimeError("/mock_map contained no finite points")
    return points


def read_start(timeout_s):
    message = rospy.wait_for_message(
        "/sim/odom", Odometry, timeout=timeout_s
    )
    return np.array(
        [
            message.pose.pose.position.x,
            message.pose.pose.position.y,
        ],
        dtype=np.float64,
    )


def obstacle_xy(points, goal_z):
    vertical = (
        (points[:, 2] >= max(0.2, goal_z - 0.6))
        & (points[:, 2] <= goal_z + 0.6)
    )
    xy = np.unique(np.round(points[vertical, :2], 3), axis=0)
    if len(xy) < 10:
        raise RuntimeError("insufficient obstacle points near flight height")
    return xy


def select_goal(points, start, args):
    obstacles = obstacle_xy(points, args.goal_z)
    tree = cKDTree(obstacles)
    rng = np.random.default_rng(args.seed + 9107)

    if args.mode == "blocked":
        candidates = obstacles
        if len(candidates) > 30000:
            candidates = candidates[
                rng.choice(len(candidates), 30000, replace=False)
            ]
        nearest = np.zeros(len(candidates))
    else:
        low = obstacles.min(axis=0) + 2.0
        high = obstacles.max(axis=0) - 2.0
        candidates = rng.uniform(low, high, size=(50000, 2))
        nearest, _ = tree.query(candidates, k=1)

    start_distance = np.linalg.norm(candidates - start[None, :], axis=1)
    if args.mode == "reachable":
        eligible = (
            (nearest >= 1.2)
            & (nearest <= 2.5)
            & (start_distance >= args.minimum_start_distance_m)
        )
    else:
        eligible = start_distance >= args.minimum_start_distance_m
    candidates = candidates[eligible]
    nearest = nearest[eligible]
    start_distance = start_distance[eligible]
    if len(candidates) == 0:
        raise RuntimeError(
            f"no {args.mode} dense goal candidate passed the constraints"
        )

    density = tree.query_ball_point(candidates, r=5.0, return_length=True)
    order = np.lexsort(
        (
            candidates[:, 1],
            candidates[:, 0],
            start_distance,
            -np.asarray(density),
        )
    )
    chosen_index = int(order[0])
    chosen = candidates[chosen_index]
    return {
        "mode": args.mode,
        "seed": args.seed,
        "goal": [float(chosen[0]), float(chosen[1]), float(args.goal_z)],
        "start_xy": start.tolist(),
        "start_distance_m": float(start_distance[chosen_index]),
        "nearest_obstacle_center_distance_m": float(nearest[chosen_index]),
        "obstacle_points_within_5m": int(density[chosen_index]),
        "vehicle_radius_m": 0.6,
    }


def main():
    args = parse_args()
    rospy.init_node("dense_goal_selector", anonymous=True)
    points = read_map(args.timeout_s)
    start = read_start(args.timeout_s)
    result = select_goal(points, start, args)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(result, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    print(" ".join(f"{value:.6f}" for value in result["goal"]))


if __name__ == "__main__":
    main()
