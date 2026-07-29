import os
import re
import torch
import random
import argparse
import numpy as np
# Use file-system sharing for DataLoader tensors to avoid the container's small
# /dev/shm (64MB) causing "DataLoader worker ... Bus error: out of shared memory".
torch.multiprocessing.set_sharing_strategy('file_system')


def find_latest_checkpoint(log_dir):
    """Scan <log_dir>/YOPO_*/epoch*.pth and return (path, epoch_index) of the
    highest epoch in the highest-numbered trial. Returns (None, 0) if nothing found."""
    if not os.path.isdir(log_dir):
        return None, 0
    trials = []
    for name in os.listdir(log_dir):
        m = re.fullmatch(r"YOPO_(\d+)", name)
        if m and os.path.isdir(os.path.join(log_dir, name)):
            trials.append((int(m.group(1)), name))
    trials.sort(reverse=True)
    for _, trial_name in trials:
        trial_path = os.path.join(log_dir, trial_name)
        ckpts = []
        for f in os.listdir(trial_path):
            m = re.fullmatch(r"epoch(\d+)\.pth", f)
            if m:
                ckpts.append((int(m.group(1)), f))
        if ckpts:
            ckpts.sort(reverse=True)
            ep, fname = ckpts[0]
            return os.path.join(trial_path, fname), ep
    return None, 0


def configure_random_seed(seed):
    random.seed(seed)
    os.environ['PYTHONHASHSEED'] = str(seed)
    np.random.seed(seed)
    torch.manual_seed(seed)
    torch.cuda.manual_seed(seed)
    torch.cuda.manual_seed_all(seed)
    torch.backends.cudnn.deterministic = True


def parser():
    parser = argparse.ArgumentParser()
    parser.add_argument("--pretrained", type=int, default=0, help="use pre-trained model?")
    parser.add_argument("--trial", type=int, default=1, help="trial of pre-trained model")
    parser.add_argument("--epoch", type=int, default=50, help="epoch of pre-trained model")
    parser.add_argument("--output_trial", type=int, default=None,
                        help="explicit output YOPO_N directory; refuses to overwrite")
    parser.add_argument("--config", type=str, default="",
                        help="config overlay filename under YOPO/config")
    parser.add_argument(
        "--additional-epochs",
        type=int,
        required=True,
        help="number of NEW epochs to train; must be a positive multiple of 5",
    )
    parser.add_argument(
        "--learning-rate",
        type=float,
        default=1.5e-4,
        help="AdamW learning rate (default: 1.5e-4)",
    )
    parser.add_argument(
        "--finetune-reset-optimizer",
        action="store_true",
        help=(
            "load only model weights from --trial/--epoch, start a new trial "
            "at epoch 0, and reset optimizer/RNG for a changed loss config"
        ),
    )
    return parser


if __name__ == "__main__":
    args = parser().parse_args()
    if args.additional_epochs <= 0 or args.additional_epochs % 5 != 0:
        parser().error("--additional-epochs must be a positive multiple of 5")
    if not np.isfinite(args.learning_rate) or args.learning_rate <= 0:
        parser().error("--learning-rate must be finite and greater than zero")
    if args.config:
        os.environ["YOPO_CONFIG"] = args.config
    from policy.yopo_trainer import YopoTrainer

    configure_random_seed(0)    # set random seed

    # save the configuration and other files
    log_dir = os.path.dirname(os.path.abspath(__file__)) + "/saved"
    os.makedirs(log_dir, exist_ok=True)
    output_path = (
        os.path.join(log_dir, f"YOPO_{args.output_trial}")
        if args.output_trial is not None else log_dir
    )
    exact_log_path = args.output_trial is not None

    resume = bool(int(os.environ.get("YOPO_RESUME", "0")))
    if args.finetune_reset_optimizer and (resume or not args.pretrained):
        parser().error(
            "--finetune-reset-optimizer requires --pretrained=1 and cannot "
            "be combined with YOPO_RESUME=1"
        )
    start_epoch = 0
    if resume and not exact_log_path:
        raise ValueError("YOPO_RESUME=1 requires --output_trial")

    if resume:
        trial_dir = output_path
        checkpoints = []
        if os.path.isdir(trial_dir):
            for name in os.listdir(trial_dir):
                match = re.fullmatch(r"epoch(\d+)\.pth", name)
                if match:
                    checkpoints.append((int(match.group(1)), name))
        if not checkpoints:
            raise FileNotFoundError(f"No checkpoint found to resume in {trial_dir}")
        start_epoch, checkpoint_name = max(checkpoints)
        checkpoint_path = os.path.join(trial_dir, checkpoint_name)
        print(f"[resume] {checkpoint_path} (epoch {start_epoch})")
    elif args.pretrained:
        checkpoint_path = log_dir + "/YOPO_{}/epoch{}.pth".format(args.trial, args.epoch)
    else:
        checkpoint_path = ""

    if exact_log_path and os.path.isdir(output_path) and not resume:
        existing_checkpoints = [
            name for name in os.listdir(output_path)
            if re.fullmatch(r"epoch\d+\.pth", name)
        ]
        if existing_checkpoints:
            raise FileExistsError(
                f"{output_path} already contains checkpoints; choose another "
                "--output_trial or set YOPO_RESUME=1"
            )

    trainer = YopoTrainer(
        learning_rate=args.learning_rate,
        batch_size=16,
        loss_weight=[1.0, 1.0],
        tensorboard_path=output_path,
        checkpoint_path=checkpoint_path,
        save_on_exit=True,
        start_epoch=start_epoch,
        exact_log_path=exact_log_path,
        restore_training_state=not args.finetune_reset_optimizer,
    )

    save_interval = int(os.environ.get("YOPO_SAVE_INTERVAL", "5"))
    target_epoch = start_epoch + args.additional_epochs
    print(f"[train] start_epoch={start_epoch}, additional_epochs={args.additional_epochs}, "
          f"target_epoch={target_epoch}, save every {save_interval}")
    trainer.train(epoch=args.additional_epochs, save_interval=save_interval)

    print("Run YOPO Finish!")
