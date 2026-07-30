#!/usr/bin/env python3
"""Deterministic clean/mask-stress evaluation for a saved checkpoint."""

import argparse
import json
import os
import tempfile
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--trial", type=int, required=True)
    parser.add_argument("--epoch", type=int, required=True)
    parser.add_argument("--config", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    os.environ["YOPO_CONFIG"] = args.config

    from policy.yopo_trainer import YopoTrainer

    root = Path(__file__).resolve().parent
    checkpoint = root / "saved" / f"YOPO_{args.trial}" / f"epoch{args.epoch}.pth"
    with tempfile.TemporaryDirectory(prefix="yopo_eval_") as log_dir:
        trainer = YopoTrainer(
            learning_rate=1.5e-4,
            batch_size=16,
            loss_weight=[1.0, 1.0],
            tensorboard_path=log_dir,
            checkpoint_path=str(checkpoint),
            save_on_exit=False,
            start_epoch=args.epoch,
            exact_log_path=True,
            # 评估只加载模型权重，不恢复优化器/RNG，也不要求当前评估配置
            # 与训练快照逐字段一致。严格快照检查应只用于继续训练。
            restore_training_state=False,
        )
        trainer.policy.eval()
        metrics = {
            "clean": trainer.eval_one_epoch(
                args.epoch, trainer.val_dataloader, "Clean"
            )
        }
        for ratio, dataloader in trainer.stress_val_dataloaders.items():
            metrics[f"mask{int(ratio * 100):02d}"] = trainer.eval_one_epoch(
                args.epoch,
                dataloader,
                f"MaskStress{int(ratio * 100):02d}",
            )

    result = {
        "trial": args.trial,
        "epoch": args.epoch,
        "config": args.config,
        "metrics": metrics,
    }
    text = json.dumps(result, indent=2, sort_keys=True)
    args.output.parent.mkdir(parents=True, exist_ok=True)
    args.output.write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()
