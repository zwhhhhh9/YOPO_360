#!/usr/bin/env python3
"""Create a SHA-verified checkpoint cleanup manifest and optionally execute it."""

import argparse
import hashlib
import json
from pathlib import Path


FULL_REMOVE = {
    47: ("x5_level_10m_a8.yaml", "early 10 m diagnostic"),
    48: ("x5_level_12m_a10.yaml", "early 12 m diagnostic"),
    49: ("x5_level_14m_a12.yaml", "early 14 m diagnostic"),
    50: ("x5_level_16m_a12.yaml", "closed-loop performance below E4"),
    51: ("x5_level_18m_a15.yaml", "closed-loop performance below E4"),
    56: ("x5_cruise15_18m_a12_mask_wc4.yaml", "wc=4 reduced speed and still collided"),
    57: ("x5_cruise15_18m_a12_mask_wc3.yaml", "low-learning-rate branch collided at 50 Hz"),
    58: (
        "x5_cruise15_18m_a20_mask_wc3.yaml",
        "A20 branch reached only 13.635 m/s at 15 Hz and did not reach the exact goal",
    ),
}

PARTIAL_REMOVE = {
    "YOPO_52/epoch1.pth": (
        "x5_level_18m_a12.yaml",
        "intermediate checkpoint; E4 epoch5 retained",
    ),
    "YOPO_52/epoch2.pth": (
        "x5_level_18m_a12.yaml",
        "intermediate checkpoint; E4 epoch5 retained",
    ),
    "YOPO_52/epoch3.pth": (
        "x5_level_18m_a12.yaml",
        "intermediate checkpoint; E4 epoch5 retained",
    ),
    "YOPO_52/epoch4.pth": (
        "x5_level_18m_a12.yaml",
        "intermediate checkpoint; E4 epoch5 retained",
    ),
    "YOPO_54/epoch10.pth": (
        "x5_cruise15_18m_a12_mask.yaml",
        "intermediate checkpoint; epoch30 parent retained",
    ),
    "YOPO_54/epoch20.pth": (
        "x5_cruise15_18m_a12_mask.yaml",
        "intermediate checkpoint; epoch30 parent retained",
    ),
    "YOPO_55/epoch20.pth": (
        "x5_cruise15_18m_a12_mask_wc3.yaml",
        "continuation regressed to two collisions in three complete runs",
    ),
}

RETAIN = {
    "YOPO_1/epoch50.pth": ("traj_opt.yaml", "official historical monocular baseline"),
    "YOPO_18/epoch50.pth": ("traj_opt.yaml", "legacy four-camera historical baseline"),
    "YOPO_36/epoch5.pth": ("traj_opt.yaml", "upstream ERP training checkpoint"),
    "YOPO_36/epoch10.pth": ("traj_opt.yaml", "upstream ERP training checkpoint"),
    "YOPO_36/epoch15.pth": ("traj_opt.yaml", "upstream ERP training checkpoint"),
    "YOPO_36/epoch20.pth": ("traj_opt.yaml", "upstream 15 m/s ERP acceptance baseline"),
    "YOPO_52/epoch5.pth": ("x5_level_18m_a12.yaml", "E4 high-speed baseline"),
    "YOPO_53/epoch10.pth": (
        "x5_cruise15_18m_a12_control.yaml",
        "Cruise-15 no-mask control",
    ),
    "YOPO_54/epoch30.pth": (
        "x5_cruise15_18m_a12_mask.yaml",
        "mask-training parent for safety tuning",
    ),
    "YOPO_55/epoch10.pth": (
        "x5_cruise15_18m_a12_mask_wc3.yaml",
        "best current static-safety candidate",
    ),
}


def digest(path):
    value = hashlib.sha256()
    with path.open("rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            value.update(block)
    return value.hexdigest()


def entry(path, saved_root, action, config, reason):
    return {
        "action": action,
        "config": config,
        "path": path.relative_to(saved_root.parents[1]).as_posix(),
        "reason": reason,
        "sha256": digest(path),
        "size_bytes": path.stat().st_size,
    }


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--execute", action="store_true")
    args = parser.parse_args()

    repo_root = Path(__file__).resolve().parents[1]
    saved_root = (repo_root / "YOPO" / "saved").resolve()
    remove_entries = []
    removal_dirs = []
    for trial, (config, reason) in FULL_REMOVE.items():
        trial_dir = saved_root / f"YOPO_{trial}"
        if trial_dir.is_dir():
            removal_dirs.append(trial_dir)
            for path in sorted(item for item in trial_dir.iterdir() if item.is_file()):
                remove_entries.append(
                    entry(path, saved_root, "remove", config, reason)
                )
    for relative, (config, reason) in PARTIAL_REMOVE.items():
        path = saved_root / relative
        if path.is_file():
            remove_entries.append(
                entry(path, saved_root, "remove", config, reason)
            )

    retain_entries = []
    for relative, (config, reason) in RETAIN.items():
        path = saved_root / relative
        if not path.is_file():
            raise FileNotFoundError(f"required retained checkpoint missing: {path}")
        retain_entries.append(entry(path, saved_root, "retain", config, reason))

    manifest = {
        "format": "yopo-checkpoint-cleanup-v1",
        "remove_count": len(remove_entries),
        "remove_size_bytes": sum(item["size_bytes"] for item in remove_entries),
        "removed": remove_entries,
        "retained": retain_entries,
    }
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(
        json.dumps(manifest, indent=2, sort_keys=True) + "\n",
        encoding="utf-8",
    )
    print(
        f"Manifest: {args.output} ({manifest['remove_count']} files, "
        f"{manifest['remove_size_bytes'] / 1024**3:.3f} GiB removable)"
    )

    if not args.execute:
        return
    for item in remove_entries:
        path = repo_root / item["path"]
        resolved = path.resolve()
        if saved_root not in resolved.parents:
            raise RuntimeError(f"refusing path outside saved root: {resolved}")
        if digest(resolved) != item["sha256"]:
            raise RuntimeError(f"checkpoint changed after manifest: {resolved}")
        resolved.unlink()
    for trial_dir in removal_dirs:
        if trial_dir.exists() and not any(trial_dir.iterdir()):
            trial_dir.rmdir()
    print(
        f"Removed {len(remove_entries)} SHA-verified files "
        f"({manifest['remove_size_bytes'] / 1024**3:.3f} GiB)."
    )


if __name__ == "__main__":
    main()
