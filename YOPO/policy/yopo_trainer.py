"""
Training Strategy
supervised learning, imitation learning, testing, rollout
"""
import os
import time
import atexit
import hashlib
import random
from pathlib import Path
import torch
import numpy as np
from torch.nn import functional as F
from rich.progress import Progress
from torch.utils.data import DataLoader
from torch.utils.tensorboard.writer import SummaryWriter

from config.config import cfg
from loss.loss_function import YOPOLoss
from policy.yopo_network import YopoNetwork
from policy.yopo_dataset import YOPODataset
from policy.state_transform import *

CHECKPOINT_FORMAT_VERSION = 2


def _plain_value(value):
    """Convert ruamel/numpy containers to torch-serializable builtins."""
    if isinstance(value, bool):
        return bool(value)
    if isinstance(value, int):
        return int(value)
    if isinstance(value, float):
        return float(value)
    if isinstance(value, str):
        return str(value)
    if isinstance(value, dict):
        return {str(key): _plain_value(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_plain_value(item) for item in value]
    if isinstance(value, np.generic):
        return value.item()
    return value


def checkpoint_sha256(path):
    if not path or not os.path.isfile(path):
        return None
    digest = hashlib.sha256()
    with open(path, "rb") as stream:
        for block in iter(lambda: stream.read(1024 * 1024), b""):
            digest.update(block)
    return digest.hexdigest()


def dataset_fingerprint(dataset_path):
    """Fingerprint dataset identity without reading every large image payload.

    An explicit YOPO_DATA_VERSION is included when supplied.  The manifest hash
    covers relative path, size and nanosecond mtime for every regular file, so a
    regenerated or edited dataset cannot silently share checkpoint provenance.
    """
    root = Path(dataset_path).resolve()
    digest = hashlib.sha256()
    version = os.environ.get("YOPO_DATA_VERSION", "").strip()
    digest.update(f"version:{version}\nroot:{root}\n".encode())
    file_count = 0
    total_bytes = 0
    if root.is_dir():
        for path in sorted(item for item in root.rglob("*") if item.is_file()):
            stat = path.stat()
            relative = path.relative_to(root).as_posix()
            digest.update(
                f"{relative}\0{stat.st_size}\0{stat.st_mtime_ns}\n".encode()
            )
            file_count += 1
            total_bytes += stat.st_size
    return {
        "algorithm": "sha256-path-size-mtime-v1",
        "digest": digest.hexdigest(),
        "root": str(root),
        "version": version or None,
        "file_count": file_count,
        "total_bytes": total_bytes,
    }


def capture_rng_state():
    numpy_state = np.random.get_state()
    state = {
        "python": random.getstate(),
        "numpy": {
            "bit_generator": numpy_state[0],
            "state": numpy_state[1].tolist(),
            "position": numpy_state[2],
            "has_gauss": numpy_state[3],
            "cached_gaussian": numpy_state[4],
        },
        "torch_cpu": torch.get_rng_state(),
    }
    if torch.cuda.is_available():
        state["torch_cuda"] = torch.cuda.get_rng_state_all()
    return state


def restore_rng_state(state):
    if not state:
        return
    random.setstate(tuple(state["python"]))
    numpy_state = state["numpy"]
    np.random.set_state((
        numpy_state["bit_generator"],
        np.asarray(numpy_state["state"], dtype=np.uint32),
        numpy_state["position"],
        numpy_state["has_gauss"],
        numpy_state["cached_gaussian"],
    ))
    torch.set_rng_state(state["torch_cpu"].cpu())
    if torch.cuda.is_available() and "torch_cuda" in state:
        torch.cuda.set_rng_state_all(state["torch_cuda"])


def load_checkpoint_file(path):
    """Return (model state, metadata) for new and legacy checkpoints."""
    try:
        payload = torch.load(path, map_location="cpu", weights_only=True)
    except TypeError:  # PyTorch < 2.0 has no weights_only keyword
        payload = torch.load(path, map_location="cpu")
    if (
        isinstance(payload, dict)
        and "model_state_dict" in payload
        and "format_version" in payload
    ):
        return payload["model_state_dict"], payload
    if isinstance(payload, dict):
        return payload, None
    raise ValueError(f"Unsupported checkpoint payload in {path}")


class YopoTrainer:
    def __init__(
            self,
            learning_rate=0.001,
            batch_size=32,
            loss_weight=[],
            tensorboard_path=None,
            checkpoint_path=None,
            save_on_exit=False,
            start_epoch=0,
            exact_log_path=False,
            restore_training_state=True,
    ):
        self.batch_size = batch_size
        self.max_grad_norm = 0.1
        self.device = torch.device("cuda" if torch.cuda.is_available() else "cpu")
        self.loss_weight = loss_weight
        if save_on_exit: self._exit_func = atexit.register(self.save_model)
        # logger
        self.progress_log = Progress()
        if exact_log_path:
            os.makedirs(tensorboard_path, exist_ok=True)
            self.tensorboard_path = tensorboard_path
            print("record tensorboard log to ", self.tensorboard_path)
        else:
            self.tensorboard_path = self.get_next_log_path(tensorboard_path)
        self.tensorboard_log = SummaryWriter(log_dir=self.tensorboard_path)
        self.start_epoch = start_epoch
        self.completed_epoch = start_epoch
        self.parent_checkpoint_sha256 = checkpoint_sha256(checkpoint_path)
        self.loaded_checkpoint = None
        # params
        self.traj_num = cfg['traj_num']

        # network
        print("Loading network...")
        self.policy = YopoNetwork()
        self.policy = self.policy.to(self.device)
        try:
            state_dict, self.loaded_checkpoint = load_checkpoint_file(checkpoint_path)
            self.policy.load_state_dict(state_dict)
            print("Checkpoint ", checkpoint_path, " loaded successfully")
        except FileNotFoundError:
            print("Training from scratch")

        # loss
        self.yopo_loss = YOPOLoss()

        # optimizer
        self.optimizer = torch.optim.AdamW(
            self.policy.parameters(), lr=learning_rate, fused=self.device.type == "cuda"
        )
        if self.loaded_checkpoint is not None and restore_training_state:
            checkpoint_epoch = int(self.loaded_checkpoint["epoch"])
            if checkpoint_epoch != self.start_epoch:
                raise ValueError(
                    f"Checkpoint epoch {checkpoint_epoch} does not match requested "
                    f"start_epoch {self.start_epoch}"
                )
            self.optimizer.load_state_dict(
                self.loaded_checkpoint["optimizer_state_dict"]
            )
            restore_rng_state(self.loaded_checkpoint.get("rng_state"))
            self.completed_epoch = checkpoint_epoch
            print(f"Optimizer and RNG state restored at epoch {checkpoint_epoch}")
        elif self.loaded_checkpoint is not None:
            print(
                "Fine-tune mode: model weights loaded; optimizer, RNG and "
                "epoch counter reset"
            )
        elif checkpoint_path:
            print("Legacy state_dict checkpoint: optimizer and RNG start fresh")

        config_data = _plain_value(cfg._data)
        config_data["_config_path"] = str(cfg.config_path)
        config_data["_trainer"] = {
            "learning_rate": learning_rate,
            "batch_size": batch_size,
            "loss_weight": list(loss_weight),
        }
        self.config_snapshot = config_data
        if self.loaded_checkpoint is not None and restore_training_state:
            loaded_config = self.loaded_checkpoint.get("config_snapshot")
            if loaded_config is not None:
                comparable_loaded = {
                    key: value
                    for key, value in loaded_config.items()
                    if not key.startswith("_")
                }
                comparable_current = {
                    key: value
                    for key, value in config_data.items()
                    if not key.startswith("_")
                }
                if comparable_loaded != comparable_current:
                    raise ValueError(
                        "Resume config does not match checkpoint config_snapshot"
                    )
        dataset_path = cfg["dataset_path"]
        if not os.path.isabs(dataset_path):
            # Dataset paths historically resolve relative to YOPO/policy.
            policy_dir = os.path.dirname(os.path.abspath(__file__))
            dataset_path = os.path.join(policy_dir, "..", dataset_path)
        self.data_fingerprint = dataset_fingerprint(dataset_path)
        if self.loaded_checkpoint is not None and restore_training_state:
            loaded_fingerprint = self.loaded_checkpoint.get("data_fingerprint")
            if (
                loaded_fingerprint is not None
                and loaded_fingerprint.get("digest")
                != self.data_fingerprint["digest"]
            ):
                raise ValueError(
                    "Dataset fingerprint changed since the resume checkpoint"
                )
        print("Network Loaded! Loading Dataset...")

        # dataset (you can adjust num_workers according to your training speed)
        self.train_dataloader = DataLoader(YOPODataset(mode='train'), batch_size=self.batch_size, shuffle=True,
                                           num_workers=4, pin_memory=True)
        self.val_dataloader = DataLoader(YOPODataset(mode='valid'), batch_size=self.batch_size, shuffle=False,
                                         num_workers=4, pin_memory=True)
        self.stress_val_dataloaders = {
            ratio: DataLoader(
                YOPODataset(mode="valid", mask_stress_ratio=ratio),
                batch_size=self.batch_size,
                shuffle=False,
                num_workers=4,
                pin_memory=True,
            )
            for ratio in (0.10, 0.20, 0.30)
        }
        print("Dataset Loaded!")

    def train(self, epoch, save_interval=None):
        with self.progress_log:
            total_progress = self.progress_log.add_task("Training", total=epoch)
            final_epoch = self.start_epoch + epoch - 1
            for self.epoch_i in range(self.start_epoch, self.start_epoch + epoch):
                self.policy.train()
                self.train_one_epoch(self.epoch_i, total_progress)
                self.policy.eval()
                self.eval_one_epoch(self.epoch_i, self.val_dataloader, "Clean")
                if self.epoch_i == final_epoch:
                    for ratio, dataloader in self.stress_val_dataloaders.items():
                        self.eval_one_epoch(
                            self.epoch_i,
                            dataloader,
                            f"MaskStress{int(ratio * 100):02d}",
                        )
                self.completed_epoch = self.epoch_i + 1
                if save_interval is not None and (self.epoch_i + 1) % save_interval == 0:
                    self.progress_log.console.log("Saving model...")
                    self.save_checkpoint(self.completed_epoch)
            self.progress_log.console.log("Train YOPO Finish!")
            self.progress_log.remove_task(total_progress)

    def train_one_epoch(self, epoch: int, total_progress):
        one_epoch_progress = self.progress_log.add_task(f"Epoch: {epoch}", total=len(self.train_dataloader))
        inspect_interval = max(1, len(self.train_dataloader) // 16)
        traj_losses, score_losses, smooth_losses, safety_losses, goal_losses, acc_losses, height_losses, start_time = [], [], [], [], [], [], [], time.time()
        for step, (depth, pos, rot, obs_b, map_id) in enumerate(self.train_dataloader):  # obs: body frame
            if depth.shape[0] != self.batch_size:  continue  # batch size == number of env

            self.optimizer.zero_grad()

            trajectory_loss, score_loss, smooth_cost, safety_cost, goal_cost, acc_cost, height_cost = self.forward_and_compute_loss(depth, pos, rot, obs_b, map_id)

            loss = self.loss_weight[0] * trajectory_loss + self.loss_weight[1] * score_loss

            # Optimize the policy
            loss.backward()
            self.optimizer.step()

            traj_losses.append(self.loss_weight[0] * trajectory_loss.item())
            score_losses.append(self.loss_weight[1] * score_loss.item())
            smooth_losses.append(self.loss_weight[0] * smooth_cost.item())
            safety_losses.append(self.loss_weight[0] * safety_cost.item())
            goal_losses.append(self.loss_weight[0] * goal_cost.item())
            acc_losses.append(self.loss_weight[0] * acc_cost.item())
            height_losses.append(self.loss_weight[0] * height_cost.item())

            if step % inspect_interval == inspect_interval - 1:
                batch_fps = inspect_interval / (time.time() - start_time)
                self.progress_log.console.log(f"Epoch: {epoch}, Traj Loss: {np.mean(traj_losses):.3g}, "
                                              f"Score Loss: {np.mean(score_losses):.3g} "
                                              f"Batch FPS: {batch_fps:.3g}")
                self.tensorboard_log.add_scalar("Train/TrajLoss", np.mean(traj_losses), epoch * len(self.train_dataloader) + step)
                self.tensorboard_log.add_scalar("Train/ScoreLoss", np.mean(score_losses), epoch * len(self.train_dataloader) + step)
                self.tensorboard_log.add_scalar("Detail/SmoothLoss", np.mean(smooth_losses), epoch * len(self.train_dataloader) + step)
                self.tensorboard_log.add_scalar("Detail/SafetyLoss", np.mean(safety_losses), epoch * len(self.train_dataloader) + step)
                self.tensorboard_log.add_scalar("Detail/GoalLoss", np.mean(goal_losses), epoch * len(self.train_dataloader) + step)
                self.tensorboard_log.add_scalar("Detail/AccelLoss", np.mean(acc_losses), epoch * len(self.train_dataloader) + step)
                self.tensorboard_log.add_scalar("Detail/HeightLoss", np.mean(height_losses), epoch * len(self.train_dataloader) + step)
                traj_losses, score_losses, smooth_losses, safety_losses, goal_losses, acc_losses, height_losses, start_time = [], [], [], [], [], [], [], time.time()

            self.progress_log.update(one_epoch_progress, advance=1)
            self.progress_log.update(total_progress, advance=1 / len(self.train_dataloader))

        self.progress_log.remove_task(one_epoch_progress)

    @torch.inference_mode()
    def eval_one_epoch(self, epoch: int, dataloader, label: str):
        one_epoch_progress = self.progress_log.add_task(
            f"Eval {label}: {epoch}", total=len(dataloader)
        )
        traj_losses, score_losses = [], []
        for step, (depth, pos, rot, obs_b, map_id) in enumerate(dataloader):  # obs: body frame
            if depth.shape[0] != self.batch_size:  continue  # batch size == num of env

            trajectory_loss, score_loss, _, _, _, _, _ = self.forward_and_compute_loss(depth, pos, rot, obs_b, map_id)

            traj_losses.append(self.loss_weight[0] * trajectory_loss.item())
            score_losses.append(self.loss_weight[1] * score_loss.item())
            self.progress_log.update(one_epoch_progress, advance=1)

        self.progress_log.console.log(
            f"Eval {label}: {epoch}, Traj Loss: {np.mean(traj_losses):.3g}, "
            f"Score Loss: {np.mean(score_losses):.3g} "
        )
        self.tensorboard_log.add_scalar(
            f"Eval/{label}/TrajLoss", np.mean(traj_losses), epoch
        )
        self.tensorboard_log.add_scalar(
            f"Eval/{label}/ScoreLoss", np.mean(score_losses), epoch
        )
        self.progress_log.remove_task(one_epoch_progress)
        return {
            "traj_loss": float(np.mean(traj_losses)),
            "score_loss": float(np.mean(score_losses)),
        }

    def forward_and_compute_loss(self, depth, pos, rot, obs_b, map_id):
        depth, pos, rot, obs_b, map_id = [x.to(self.device) for x in [depth, pos, rot, obs_b, map_id]]
        fixed_height = cfg["fixed_height"]

        # 1. pre-process
        goal_w, start_vel_w, start_acc_w = state_body2world(pos, rot, obs_b[:, 6:9], obs_b[:, 0:3], obs_b[:, 3:6])
        goal_w[:, 2] = fixed_height
        start_state_w = torch.stack([pos, start_vel_w, start_acc_w], dim=1)

        # 2. forward propagation
        endstate, score = self.policy.inference(depth, obs_b)

        # 3. post-process [B, V, H, 9] -> [B*V*H, 9]
        endstate_flat = endstate.permute(0, 2, 3, 1).reshape(self.batch_size * self.traj_num, 9)
        score_flat = score.reshape(self.batch_size * self.traj_num)

        pos_expanded = pos.repeat_interleave(self.traj_num, dim=0)  # [B*V*H, 3]
        rot_expanded = rot.repeat_interleave(self.traj_num, dim=0)  # [B*V*H, 3, 3]
        start_state_w = start_state_w.repeat_interleave(self.traj_num, dim=0)  # [B*V*H, 3, 3]
        goal_w = goal_w.repeat_interleave(self.traj_num, dim=0)  # [B*V*H, 3]

        # [B*V*H, 3] [B*V*H, 3] [B*V*H, 3]
        end_pos_w, end_vel_w, end_acc_w = state_body2world(
            pos_expanded, rot_expanded,
            endstate_flat[:, 0:3],
            endstate_flat[:, 3:6],
            endstate_flat[:, 6:9]
        )
        end_pos_w[:, 2] = fixed_height
        # [B*V*H, 3, 3]: [px, py, pz; vx, vy, vz; ax, ay, az]
        end_state_w = torch.stack([end_pos_w, end_vel_w, end_acc_w], dim=1)

        smooth_cost, safety_cost, goal_cost, acc_cost, height_cost = self.yopo_loss(start_state_w, end_state_w, goal_w, map_id)
        trajectory_loss = (smooth_cost + safety_cost + goal_cost + acc_cost + height_cost).mean()

        score_label = (smooth_cost + safety_cost + goal_cost + acc_cost + height_cost).clone().detach()
        score_loss = F.smooth_l1_loss(score_flat, score_label)
        return trajectory_loss, score_loss, smooth_cost.mean(), safety_cost.mean(), goal_cost.mean(), acc_cost.mean(), height_cost.mean()

    def checkpoint_payload(self, epoch):
        return {
            "format_version": CHECKPOINT_FORMAT_VERSION,
            "model_state_dict": self.policy.state_dict(),
            "optimizer_state_dict": self.optimizer.state_dict(),
            "epoch": int(epoch),
            "rng_state": capture_rng_state(),
            "config_snapshot": self.config_snapshot,
            "parent_checkpoint_sha256": self.parent_checkpoint_sha256,
            "data_fingerprint": self.data_fingerprint,
        }

    def save_checkpoint(self, epoch, overwrite=False):
        policy_path = os.path.join(self.tensorboard_path, f"epoch{epoch}.pth")
        if os.path.exists(policy_path) and not overwrite:
            self.progress_log.console.log(
                f"Checkpoint already exists; preserving complete node: {policy_path}"
            )
            return policy_path
        temporary_path = policy_path + ".tmp"
        torch.save(self.checkpoint_payload(epoch), temporary_path)
        os.replace(temporary_path, policy_path)
        return policy_path

    def save_model(self):
        completed_epoch = getattr(self, "completed_epoch", 0)
        start_epoch = getattr(self, "start_epoch", 0)
        if completed_epoch > start_epoch and completed_epoch % 10 == 0:
            policy_path = os.path.join(
                self.tensorboard_path, f"epoch{completed_epoch}.pth"
            )
            if not os.path.exists(policy_path):
                self.progress_log.console.log("Saving model...")
                self.save_checkpoint(completed_epoch)
        if hasattr(self, "_exit_func"):
            atexit.unregister(self._exit_func)

    def get_next_log_path(self, base_path):
        nums = [int(name.split("_")[1])
                for name in os.listdir(base_path)
                if os.path.isdir(os.path.join(base_path, name)) and name.startswith("YOPO_") and name.split("_")[1].isdigit()]
        next_n = max(nums, default=-1) + 1
        next_path = os.path.join(base_path, f"YOPO_{next_n}")
        os.makedirs(next_path, exist_ok=False)
        print("record tensorboard log to ", next_path)
        return next_path
