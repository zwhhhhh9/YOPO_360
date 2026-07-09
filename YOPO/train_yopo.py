import os
import re
import torch
import random
import argparse
import numpy as np
# Use file-system sharing for DataLoader tensors to avoid the container's small
# /dev/shm (64MB) causing "DataLoader worker ... Bus error: out of shared memory".
torch.multiprocessing.set_sharing_strategy('file_system')
from policy.yopo_trainer import YopoTrainer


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
    return parser


if __name__ == "__main__":
    args = parser().parse_args()
    configure_random_seed(0)    # set random seed

    # save the configuration and other files
    log_dir = os.path.dirname(os.path.abspath(__file__)) + "/saved"
    os.makedirs(log_dir, exist_ok=True)

    resume = bool(int(os.environ.get("YOPO_RESUME", "0")))
    start_epoch = 0
    if args.pretrained:
        checkpoint_path = log_dir + "/YOPO_{}/epoch{}.pth".format(args.trial, args.epoch)
    elif resume:
        ckpt, ep = find_latest_checkpoint(log_dir)
        if ckpt is not None:
            print(f"[resume] found latest checkpoint: {ckpt} (epoch {ep})")
            checkpoint_path = ckpt
            start_epoch = ep
        else:
            print("[resume] no existing checkpoint, training from scratch")
            checkpoint_path = ""
    else:
        checkpoint_path = ""

    trainer = YopoTrainer(
        learning_rate=1.5e-4,
        batch_size=16,
        loss_weight=[1.0, 1.0],
        tensorboard_path=log_dir,
        checkpoint_path=checkpoint_path,
        save_on_exit=True,
    )

    n_epoch = int(os.environ.get("YOPO_EPOCH", "50"))
    save_interval = int(os.environ.get("YOPO_SAVE_INTERVAL", "5"))
    remaining = max(1, n_epoch - start_epoch)
    print(f"[train] start_epoch={start_epoch}, total_target={n_epoch}, will train {remaining} more epochs, save every {save_interval}")
    trainer.train(epoch=remaining, save_interval=save_interval)

    print("Run YOPO Finish!")
