#!/usr/bin/env python3
"""Create the early sparse-screen decision before a full 30-run matrix."""

import argparse
import hashlib
import json
import statistics
from pathlib import Path


def load_rows(root):
    paths = sorted(root.glob("seed*/result.json"))
    return [json.loads(path.read_text(encoding="utf-8")) for path in paths]


def digest(path):
    value = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            value.update(block)
    return value.hexdigest()


def metrics(rows):
    return {
        "run_count": len(rows),
        "success_count": sum(
            row["collision"] is False and row["goal_reached"] for row in rows
        ),
        "failed_seeds": [
            row["seed"]
            for row in rows
            if row["collision"] is not False or not row["goal_reached"]
        ],
        "steady_speed_mps": statistics.fmean(
            row["steady_mean_speed_mps"] for row in rows
        ),
        "p95_jerk_worst_mps3": max(row["p95_jerk_mps3"] for row in rows),
        "minimum_surface_clearance_m": min(
            row["minimum_surface_clearance_m"] for row in rows
        ),
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--candidate", required=True)
    parser.add_argument("--trial", type=int, required=True)
    parser.add_argument("--epoch", type=int, required=True)
    parser.add_argument("--candidate-dir", type=Path, required=True)
    parser.add_argument("--parent-dir", type=Path, required=True)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    current = metrics(load_rows(args.candidate_dir))
    parent = metrics(load_rows(args.parent_dir))
    checks = {
        "ten_runs_complete": current["run_count"] == 10,
        "at_least_one_more_success": (
            current["success_count"] >= parent["success_count"] + 1
        ),
        "speed_at_least_97pct_parent": (
            current["steady_speed_mps"] >= 0.97 * parent["steady_speed_mps"]
        ),
        "jerk_regression_at_most_10pct": (
            current["p95_jerk_worst_mps3"]
            <= 1.10 * parent["p95_jerk_worst_mps3"]
        ),
        "clearance_regression_at_most_0_1m": (
            current["minimum_surface_clearance_m"]
            >= parent["minimum_surface_clearance_m"] - 0.1
        ),
    }
    result = {
        "candidate": args.candidate,
        "trial": args.trial,
        "epoch": args.epoch,
        "stage": "sparse_screen",
        "promote": all(checks.values()),
        "checkpoint": str(args.checkpoint),
        "checkpoint_sha256": digest(args.checkpoint),
        "checks": checks,
        "metrics": current,
        "parent_metrics": parent,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(result, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(result, indent=2, sort_keys=True))
    raise SystemExit(0 if result["promote"] else 1)


if __name__ == "__main__":
    main()
