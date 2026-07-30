#!/usr/bin/env python3
"""Create the machine-readable decision required before another 10-epoch block."""

import argparse
import json
from pathlib import Path


def read(path):
    return json.loads(path.read_text(encoding="utf-8"))


def fault_loss(report):
    values = []
    for name in ("mask10", "mask20", "mask30"):
        metric = report["metrics"][name]
        values.extend((metric["traj_loss"], metric["score_loss"]))
    return sum(values) / len(values)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--epoch", type=int, required=True)
    parser.add_argument("--current-summary", type=Path, required=True)
    parser.add_argument("--previous-summary", type=Path, required=True)
    parser.add_argument("--current-offline", type=Path, required=True)
    parser.add_argument("--previous-offline", type=Path, required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()

    current = read(args.current_summary)
    previous = read(args.previous_summary)
    current_offline = read(args.current_offline)
    previous_offline = read(args.previous_offline)

    current_speed = current.get("clear_steady_mean_speed_mps")
    previous_speed = previous.get("clear_steady_mean_speed_mps")
    speed_gain = (
        current_speed - previous_speed
        if current_speed is not None and previous_speed is not None
        else None
    )
    previous_fault = fault_loss(previous_offline)
    current_fault = fault_loss(current_offline)
    fault_improvement = (
        (previous_fault - current_fault) / previous_fault
        if previous_fault > 0
        else None
    )

    safety = (
        current.get("obstacle_unknown_collision_count", 0) == 0
        and current.get("max_acceleration_mps2") is not None
        and current["max_acceleration_mps2"] <= 25.0
        and current.get("p95_acceleration_mps2_worst_run") is not None
        and current["p95_acceleration_mps2_worst_run"] <= 20.0
        and current.get("minimum_surface_clearance_m") is not None
        and current["minimum_surface_clearance_m"] >= 0.2
    )
    material_gain = (
        (speed_gain is not None and speed_gain >= 0.2)
        or (fault_improvement is not None and fault_improvement >= 0.05)
    )
    decision = {
        "epoch": args.epoch,
        "promote": bool(safety and material_gain),
        "safety_not_degraded": bool(safety),
        "speed_gain_mps": speed_gain,
        "fault_loss_improvement_ratio": fault_improvement,
        "reason": (
            "safety passed and a material gain was measured"
            if safety and material_gain
            else "promotion rule not met"
        ),
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(decision, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    print(json.dumps(decision, indent=2, sort_keys=True))
    raise SystemExit(0 if decision["promote"] else 1)


if __name__ == "__main__":
    main()
