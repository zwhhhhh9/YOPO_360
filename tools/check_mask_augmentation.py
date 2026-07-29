#!/usr/bin/env python3
"""Generate the required 10k-sample structured-mask statistics report."""

import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "YOPO"))


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument(
        "--config", default="x5_cruise15_18m_a12_mask.yaml"
    )
    parser.add_argument("--samples", type=int, default=10000)
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    os.environ["YOPO_CONFIG"] = args.config

    from config.config import cfg
    from policy.depth_mask import (
        mask_augmentation_settings,
        structured_mask_dropout,
    )

    settings = mask_augmentation_settings(cfg)
    valid = np.ones(
        (int(cfg["image_height"]), int(cfg["image_width"])), dtype=bool
    )
    rng = np.random.default_rng(0)
    ratios = []
    triggered = 0
    minimum_valid = 1.0
    for _ in range(args.samples):
        output, ratio = structured_mask_dropout(valid, settings, rng)
        ratios.append(ratio)
        triggered += ratio > 0
        minimum_valid = min(minimum_valid, float(output.mean()))

    nonzero = [ratio for ratio in ratios if ratio > 0]
    report = {
        "config": args.config,
        "samples": args.samples,
        "trigger_rate": triggered / args.samples,
        "dropout_ratio_p05": float(np.percentile(nonzero, 5)),
        "dropout_ratio_p50": float(np.percentile(nonzero, 50)),
        "dropout_ratio_p95": float(np.percentile(nonzero, 95)),
        "dropout_ratio_max": max(nonzero),
        "minimum_valid_ratio": minimum_valid,
    }
    text = json.dumps(report, indent=2, sort_keys=True)
    print(text)
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        args.output.write_text(text + "\n", encoding="utf-8")


if __name__ == "__main__":
    main()
