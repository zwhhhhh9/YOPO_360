#!/usr/bin/env python3
"""Summarize and gate a fixed Cruise-15 closed-loop evaluation matrix."""

import argparse
import json
import statistics
import sys
from pathlib import Path


def finite(values):
    return [value for value in values if value is not None]


def mean(values):
    values = finite(values)
    return statistics.fmean(values) if values else None


def maximum(values):
    values = finite(values)
    return max(values) if values else None


def minimum(values):
    values = finite(values)
    return min(values) if values else None


def surface_clearance(row):
    value = row.get("minimum_surface_clearance_m")
    if value is not None:
        return value
    center = row.get("minimum_center_to_obstacle_m", row.get("minimum_clearance_m"))
    radius = row.get("vehicle_radius_m", 0.6)
    return center - radius if center is not None else None


def load_results(root):
    paths = sorted(root.glob("**/seed*/result.json"))
    return paths, [json.loads(path.read_text(encoding="utf-8")) for path in paths]

def load_offline(path):
    if path is None:
        return None
    return json.loads(path.read_text(encoding="utf-8"))


def loss_pair(metrics, name):
    values = metrics["metrics"][name]
    return values["traj_loss"], values["score_loss"]


def combined_fault_loss(metrics):
    values = []
    for name in ("mask10", "mask20", "mask30"):
        values.extend(loss_pair(metrics, name))
    return mean(values)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("result_dir", type=Path)
    parser.add_argument("--baseline-dir", type=Path)
    parser.add_argument("--offline-control", type=Path)
    parser.add_argument("--offline-candidate", type=Path)
    parser.add_argument(
        "--only-scenario",
        choices=("clear", "sparse", "medium"),
        help="Exploratory subset only; formal --check still requires all 30 runs.",
    )
    parser.add_argument(
        "--expected-rate-hz",
        type=float,
        default=15.0,
        help="Expected depth input and replanning rate (default: 15 Hz).",
    )
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    if args.expected_rate_hz <= 0.0:
        parser.error("--expected-rate-hz must be greater than zero")

    paths, results = load_results(args.result_dir)
    if args.only_scenario:
        selected = [
            (path, row)
            for path, row in zip(paths, results)
            if row["scenario"] == args.only_scenario
        ]
        paths = [path for path, _ in selected]
        results = [row for _, row in selected]
    if not results:
        raise SystemExit(f"No result.json files under {args.result_dir}")

    obstacle = [row for row in results if row["scenario"] != "clear"]
    clear = [row for row in results if row["scenario"] == "clear"]
    successful = [
        row
        for row in obstacle
        if row.get("exact_goal_reached", row["goal_reached"])
        and row["collision"] is False
    ]
    unknown_collision = [
        row for row in obstacle if row["collision"] is None
    ]
    summary = {
        "result_dir": str(args.result_dir),
        "expected_rate_hz": args.expected_rate_hz,
        "run_count": len(results),
        "scenario_counts": {
            name: sum(row["scenario"] == name for row in results)
            for name in ("clear", "sparse", "medium")
        },
        "clear_steady_mean_speed_mps": mean(
            [row["steady_mean_speed_mps"] for row in clear]
        ),
        "obstacle_collision_free_arrival_rate": (
            len(successful) / len(obstacle) if obstacle else None
        ),
        "obstacle_unknown_collision_count": len(unknown_collision),
        "minimum_clearance_m": minimum(
            [row["minimum_clearance_m"] for row in results]
        ),
        "minimum_surface_clearance_m": minimum(
            [surface_clearance(row) for row in results]
        ),
        "avoidance_onset_observed_runs": sum(
            row.get("avoidance_onset_obstacle_distance_m") is not None
            for row in obstacle
        ),
        "mean_avoidance_onset_obstacle_distance_m": mean(
            [
                row.get("avoidance_onset_obstacle_distance_m")
                for row in obstacle
            ]
        ),
        "max_avoidance_onset_obstacle_distance_m": maximum(
            [
                row.get("avoidance_onset_obstacle_distance_m")
                for row in obstacle
            ]
        ),
        "max_acceleration_mps2": maximum(
            [row["max_acceleration_mps2"] for row in results]
        ),
        "max_commanded_acceleration_mps2": maximum(
            [row.get("max_commanded_acceleration_mps2") for row in results]
        ),
        "p95_acceleration_mps2_worst_run": maximum(
            [row.get("p95_acceleration_mps2") for row in results]
        ),
        "p95_total_ms_worst_run": maximum(
            [row["p95_total_ms"] for row in results]
        ),
        "p95_jerk_mps3_worst_run": maximum(
            [row["p95_jerk_mps3"] for row in results]
        ),
        "mean_depth_input_hz": mean(
            [row.get("mean_depth_input_hz") for row in results]
        ),
        "mean_replan_hz": mean(
            [row.get("mean_replan_hz") for row in results]
        ),
        "max_dropped_depth_pct": maximum(
            [row.get("max_dropped_depth_pct") for row in results]
        ),
        "max_p95_depth_interval_ms": maximum(
            [row.get("max_p95_depth_interval_ms") for row in results]
        ),
        "p95_depth_age_ms_worst_run": maximum(
            [row.get("p95_depth_age_ms") for row in results]
        ),
    }

    baseline = None
    if args.baseline_dir:
        _, baseline_rows = load_results(args.baseline_dir)
        if baseline_rows:
            baseline = {
                "p95_total_ms_worst_run": maximum(
                    [row["p95_total_ms"] for row in baseline_rows]
                ),
                "p95_jerk_mps3_worst_run": maximum(
                    [row["p95_jerk_mps3"] for row in baseline_rows]
                ),
                "minimum_clearance_m": minimum(
                    [row["minimum_clearance_m"] for row in baseline_rows]
                ),
                "minimum_surface_clearance_m": minimum(
                    [surface_clearance(row) for row in baseline_rows]
                ),
            }
            summary["baseline"] = baseline

    offline_control = load_offline(args.offline_control)
    offline_candidate = load_offline(args.offline_candidate)
    if (offline_control is None) != (offline_candidate is None):
        raise SystemExit(
            "--offline-control and --offline-candidate must be supplied together"
        )
    if offline_control is not None:
        control_clean = loss_pair(offline_control, "clean")
        candidate_clean = loss_pair(offline_candidate, "clean")
        control_fault = combined_fault_loss(offline_control)
        candidate_fault = combined_fault_loss(offline_candidate)
        summary["offline"] = {
            "control": str(args.offline_control),
            "candidate": str(args.offline_candidate),
            "clean_traj_loss_ratio": candidate_clean[0] / control_clean[0],
            "clean_score_loss_ratio": candidate_clean[1] / control_clean[1],
            "fault_combined_loss_ratio": candidate_fault / control_fault,
        }

    checks = {
        "complete_30_run_matrix": len(results) == 30,
        "steady_cruise_at_least_15_mps": (
            summary["clear_steady_mean_speed_mps"] is not None
            and summary["clear_steady_mean_speed_mps"] >= 15.0
        ),
        "obstacle_success_at_least_95pct": (
            summary["obstacle_collision_free_arrival_rate"] is not None
            and summary["obstacle_collision_free_arrival_rate"] >= 0.95
        ),
        "no_unknown_obstacle_collision": len(unknown_collision) == 0,
        "minimum_surface_clearance_at_least_0_2m": (
            summary["minimum_surface_clearance_m"] is not None
            and summary["minimum_surface_clearance_m"] >= 0.2
        ),
        "p95_acceleration_at_most_20mps2": (
            summary["p95_acceleration_mps2_worst_run"] is not None
            and summary["p95_acceleration_mps2_worst_run"] <= 20.0
        ),
        "max_acceleration_at_most_25mps2": (
            summary["max_acceleration_mps2"] is not None
            and summary["max_acceleration_mps2"] <= 25.0
        ),
        "depth_rate_matches_expected_within_10pct": (
            summary["mean_depth_input_hz"] is not None
            and 0.9 * args.expected_rate_hz
            <= summary["mean_depth_input_hz"]
            <= 1.1 * args.expected_rate_hz
        ),
        "replan_rate_matches_expected_within_10pct": (
            summary["mean_replan_hz"] is not None
            and 0.9 * args.expected_rate_hz
            <= summary["mean_replan_hz"]
            <= 1.1 * args.expected_rate_hz
        ),
        "depth_and_replan_rate_match": (
            summary["mean_depth_input_hz"] is not None
            and summary["mean_replan_hz"] is not None
            and abs(
                summary["mean_depth_input_hz"] - summary["mean_replan_hz"]
            ) <= 0.10 * summary["mean_depth_input_hz"]
        ),
        "dropped_depth_below_1pct": (
            summary["max_dropped_depth_pct"] is not None
            and summary["max_dropped_depth_pct"] < 1.0
        ),
        "p95_depth_interval_at_most_75ms": (
            summary["max_p95_depth_interval_ms"] is not None
            and summary["max_p95_depth_interval_ms"] <= 75.0
        ),
        "p95_depth_age_at_most_20ms": (
            summary["p95_depth_age_ms_worst_run"] is not None
            and summary["p95_depth_age_ms_worst_run"] <= 20.0
        ),
        "p95_total_latency_at_most_50ms": (
            summary["p95_total_ms_worst_run"] is not None
            and summary["p95_total_ms_worst_run"] <= 50.0
        ),
    }
    if offline_control is not None:
        checks["clean_validation_regression_at_most_5pct"] = (
            summary["offline"]["clean_traj_loss_ratio"] <= 1.05
            and summary["offline"]["clean_score_loss_ratio"] <= 1.05
        )
        checks["mask_fault_improvement_at_least_10pct"] = (
            summary["offline"]["fault_combined_loss_ratio"] <= 0.90
        )
    elif args.check:
        checks["offline_metrics_supplied"] = False
    if baseline:
        checks["latency_regression_at_most_10pct"] = (
            baseline["p95_total_ms_worst_run"] is not None
            and summary["p95_total_ms_worst_run"] is not None
            and summary["p95_total_ms_worst_run"]
            <= 1.10 * baseline["p95_total_ms_worst_run"]
        )
        checks["jerk_regression_at_most_10pct"] = (
            baseline["p95_jerk_mps3_worst_run"] is not None
            and summary["p95_jerk_mps3_worst_run"] is not None
            and summary["p95_jerk_mps3_worst_run"]
            <= 1.10 * baseline["p95_jerk_mps3_worst_run"]
        )
        checks["clearance_regression_at_most_0_1m"] = (
            baseline["minimum_surface_clearance_m"] is not None
            and summary["minimum_surface_clearance_m"] is not None
            and summary["minimum_surface_clearance_m"]
            >= baseline["minimum_surface_clearance_m"] - 0.1
        )
    summary["checks"] = checks
    summary["accepted"] = all(checks.values())

    output = json.dumps(summary, indent=2, sort_keys=True)
    print(output)
    output_path = args.output or args.result_dir / "summary.json"
    output_path.write_text(output + "\n", encoding="utf-8")
    if args.check and not summary["accepted"]:
        sys.exit(1)


if __name__ == "__main__":
    main()
