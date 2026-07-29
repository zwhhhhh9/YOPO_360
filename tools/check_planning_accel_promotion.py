#!/usr/bin/env python3
"""Gate one staged S60/planning-acceleration candidate against its direct parent."""

import argparse
import hashlib
import json
from pathlib import Path


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def digest(path):
    value = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            value.update(block)
    return value.hexdigest()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--candidate", required=True)
    parser.add_argument("--trial", type=int, required=True)
    parser.add_argument("--epoch", type=int, choices=(5, 10, 15, 20), required=True)
    parser.add_argument("--summary", type=Path, required=True)
    parser.add_argument("--parent-summary", type=Path, required=True)
    parser.add_argument("--offline", type=Path, required=True)
    parser.add_argument("--parent-offline", type=Path, required=True)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    current = read(args.summary)
    parent = read(args.parent_summary)
    offline = read(args.offline)
    parent_offline = read(args.parent_offline)

    def fault(report):
        values = []
        for name in ("mask10", "mask20", "mask30"):
            values.extend(report["metrics"][name].values())
        return sum(values) / len(values)

    current_success = current["obstacle_collision_free_arrival_rate"]
    parent_success = parent["obstacle_collision_free_arrival_rate"]
    checks = {
        "complete_30_run_matrix": current["run_count"] == 30,
        "obstacle_success_gain_at_least_5pp": (
            current_success >= parent_success + 0.05 - 1e-9
        ),
        "no_unknown_collision": current["obstacle_unknown_collision_count"] == 0,
        "clear_speed_at_least_97pct_parent": (
            current["clear_steady_mean_speed_mps"]
            >= 0.97 * parent["clear_steady_mean_speed_mps"]
        ),
        "p95_acceleration_at_most_20": (
            current["p95_acceleration_mps2_worst_run"] <= 20.0
        ),
        "commanded_acceleration_at_most_25": (
            current["max_commanded_acceleration_mps2"] <= 25.0 + 1e-6
        ),
        "jerk_regression_at_most_10pct": (
            current["p95_jerk_mps3_worst_run"]
            <= 1.10 * parent["p95_jerk_mps3_worst_run"]
        ),
        "latency_regression_at_most_10pct": (
            current["p95_total_ms_worst_run"]
            <= 1.10 * parent["p95_total_ms_worst_run"]
        ),
        "clearance_regression_at_most_0_1m": (
            current["minimum_surface_clearance_m"]
            >= parent["minimum_surface_clearance_m"] - 0.1
        ),
        "clean_traj_regression_at_most_5pct": (
            offline["metrics"]["clean"]["traj_loss"]
            <= 1.05 * parent_offline["metrics"]["clean"]["traj_loss"]
        ),
        "clean_score_regression_at_most_5pct": (
            offline["metrics"]["clean"]["score_loss"]
            <= 1.05 * parent_offline["metrics"]["clean"]["score_loss"]
        ),
        "mask_fault_not_degraded": fault(offline) <= fault(parent_offline),
    }
    promote = all(checks.values())
    result = {
        "candidate": args.candidate,
        "trial": args.trial,
        "epoch": args.epoch,
        "promote": promote,
        "deployment_qualified": promote and current_success >= 0.95,
        "checkpoint": str(args.checkpoint),
        "checkpoint_sha256": digest(args.checkpoint),
        "checks": checks,
        "metrics": {
            "obstacle_success": current_success,
            "parent_obstacle_success": parent_success,
            "clear_speed_mps": current["clear_steady_mean_speed_mps"],
            "parent_clear_speed_mps": parent["clear_steady_mean_speed_mps"],
        },
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(result, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result, indent=2, sort_keys=True))
    raise SystemExit(0 if promote else 1)


if __name__ == "__main__":
    main()
