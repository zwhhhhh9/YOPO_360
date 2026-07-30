#!/usr/bin/env python3
"""Gate reachable and deliberately blocked dense-goal terminal behavior."""

import argparse
import json
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("result_dir", type=Path)
    parser.add_argument("--check", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()

    rows = []
    for path in sorted(args.result_dir.glob("dense_*/seed*/result.json")):
        rows.append(json.loads(path.read_text(encoding="utf-8")))
    reachable = [row for row in rows if row["scenario"] == "dense_reachable"]
    blocked = [row for row in rows if row["scenario"] == "dense_blocked"]

    reachable_success = [
        row for row in reachable
        if row.get("exact_goal_reached") and row.get("collision") is False
    ]
    blocked_success = [
        row for row in blocked
        if row.get("near_goal_safe_stop")
        and not row.get("exact_goal_reached")
        and row.get("collision") is False
        and row.get("terminal_completion_from_5m_s") is not None
        and row["terminal_completion_from_5m_s"] <= 6.0
    ]
    summary = {
        "reachable_runs": len(reachable),
        "reachable_exact_collision_free_rate": (
            len(reachable_success) / len(reachable) if reachable else None
        ),
        "blocked_runs": len(blocked),
        "blocked_safe_stop_rate": (
            len(blocked_success) / len(blocked) if blocked else None
        ),
    }
    summary["checks"] = {
        "ten_reachable_runs": len(reachable) >= 10,
        "reachable_exact_rate_at_least_95pct": (
            summary["reachable_exact_collision_free_rate"] is not None
            and summary["reachable_exact_collision_free_rate"] >= 0.95
        ),
        "ten_blocked_runs": len(blocked) >= 10,
        "blocked_safe_stop_rate_100pct": (
            summary["blocked_safe_stop_rate"] == 1.0
        ),
    }
    summary["accepted"] = all(summary["checks"].values())
    output = json.dumps(summary, indent=2, sort_keys=True)
    print(output)
    output_path = args.output or args.result_dir / "dense_goal_summary.json"
    output_path.write_text(output + "\n", encoding="utf-8")
    if args.check and not summary["accepted"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()
