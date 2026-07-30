import os, sys
import cv2
import time
import torch
import numpy as np
from torch.utils.data import Dataset, DataLoader
from scipy.spatial.transform import Rotation as R
sys.path.append(os.path.abspath(os.path.join(os.path.dirname(__file__), "..")))
from config.config import cfg
from policy.depth_mask import (
    fill_invalid_depth,
    mask_augmentation_settings,
    structured_mask_dropout,
    valid_depth_mask,
)


class YOPODataset(Dataset):
    def __init__(self, mode='train', val_ratio=0.1, mask_stress_ratio=None):
        super(YOPODataset, self).__init__()
        self.mode = mode
        self.mask_stress_ratio = mask_stress_ratio
        self._mask_rng = None
        # image params
        self.height = int(cfg["image_height"])
        self.width = int(cfg["image_width"])
        self.in_channels = int(cfg["image_channels"])
        # ramdom state: yaw-locked / 360°-avoidance: vx is isotropic (no log-normal forward bias)
        self.vel_max = cfg["vel_max_train"]
        self.acc_max = cfg["acc_max_train"]
        self.vx_isotropic = bool(cfg["vx_isotropic"]) if "vx_isotropic" in cfg._data else False
        if not self.vx_isotropic:
            self.vx_lognorm_mean = np.log(1 - cfg["vx_mean_unit"])
            self.vx_logmorm_sigma = np.log(cfg["vx_std_unit"])
        self.v_mean = np.array([cfg["vx_mean_unit"], cfg["vy_mean_unit"], cfg["vz_mean_unit"]])
        self.v_std = np.array([cfg["vx_std_unit"], cfg["vy_std_unit"], cfg["vz_std_unit"]])
        self.speed_mixture = (
            list(cfg["speed_mixture"])
            if "speed_mixture" in cfg._data else None
        )
        self.vz_fraction_std = float(
            cfg["vz_fraction_std"]
            if "vz_fraction_std" in cfg._data else 0.12
        )
        self.vz_fraction_max = float(
            cfg["vz_fraction_max"]
            if "vz_fraction_max" in cfg._data else 0.30
        )
        self.a_mean = np.array([cfg["ax_mean_unit"], cfg["ay_mean_unit"], cfg["az_mean_unit"]])
        self.a_std = np.array([cfg["ax_std_unit"], cfg["ay_std_unit"], cfg["az_std_unit"]])
        self.acceleration_mixture = (
            list(cfg["acceleration_mixture"])
            if "acceleration_mixture" in cfg._data else None
        )
        self.goal_length = cfg['goal_length']
        self.fixed_height = cfg["fixed_height"]
        self.goal_pitch_std = cfg["goal_pitch_std"]
        self.goal_yaw_std = cfg["goal_yaw_std"]
        self.goal_yaw_uniform = bool(cfg["goal_yaw_uniform"]) if "goal_yaw_uniform" in cfg._data else False
        self.mask_settings = mask_augmentation_settings(cfg)
        self.validation_map_index = (
            int(cfg["validation_map_index"])
            if "validation_map_index" in cfg._data else None
        )
        if mode == 'train': self.print_data()

        # dataset
        base_dir = os.path.dirname(os.path.abspath(__file__))
        data_dir = os.path.join(base_dir, "../", cfg["dataset_path"])
        self.img_list, self.map_idx, self.positions, self.quaternions = [], [], np.empty((0, 3), dtype=np.float32), np.empty((0, 4), dtype=np.float32)

        datafolders = [f.path for f in os.scandir(data_dir) if f.is_dir()]
        datafolders.sort(key=lambda x: int(os.path.basename(x)))
        if mode == 'train':
            print("Datafolders:")
            for folder in datafolders:
                print("    ", folder)

        print("Loading", mode, "dataset")
        for data_idx in range(len(datafolders)):
            datafolder = datafolders[data_idx]

            # collect depth PNGs only — exclude validity masks (suffix "_m.png")
            image_file_names = [datafolder + "/" + filename
                                for filename in os.listdir(datafolder)
                                if os.path.splitext(filename)[1] == '.png' and not filename.endswith('_m.png')]
            image_file_names.sort(key=lambda x: int(os.path.basename(x).split('.')[0].split("_")[1]))  # sort by filename to align with the label

            states = np.loadtxt(data_dir + f"/pose-{data_idx}.csv", delimiter=',', skiprows=1).astype(np.float32)
            positions = states[:, 0:3]
            quaternions = states[:, 3:7]

            if self.validation_map_index is not None:
                use_folder = (
                    mode == "valid" and data_idx == self.validation_map_index
                ) or (
                    mode == "train" and data_idx != self.validation_map_index
                )
                if not use_folder:
                    continue
                selected_names = image_file_names
                selected_positions = positions
                selected_quaternions = quaternions
            else:
                # Legacy deterministic image split for old profiles.
                indices = np.arange(len(image_file_names))
                split_rng = np.random.default_rng(data_idx)
                split_rng.shuffle(indices)
                val_count = max(1, int(round(len(indices) * val_ratio)))
                selected = indices[-val_count:] if mode == "valid" else indices[:-val_count]
                selected_names = [image_file_names[index] for index in selected]
                selected_positions = positions[selected]
                selected_quaternions = quaternions[selected]

            if mode == 'train':
                self.img_list.extend(selected_names)
                self.positions = np.vstack((self.positions, selected_positions.astype(np.float32)))
                self.quaternions = np.vstack((self.quaternions, selected_quaternions.astype(np.float32)))
                self.map_idx.extend([data_idx] * len(selected_names))
            elif mode == 'valid':
                self.img_list.extend(selected_names)
                self.positions = np.vstack((self.positions, selected_positions.astype(np.float32)))
                self.quaternions = np.vstack((self.quaternions, selected_quaternions.astype(np.float32)))
                self.map_idx.extend([data_idx] * len(selected_names))
            else:
                raise ValueError(f"Invalid mode {mode}. Choose from 'train', 'valid'.")

        print(f"=============== {mode.capitalize()} Data Summary ===============")
        print(f"{'Images'      :<12} | Count: {len(self.img_list):<3} |  Shape: {self.width},{self.height}")
        print(f"{'Positions'   :<12} | Count: {self.positions.shape[0]:<3} |  Shape: {self.positions.shape[1]}")
        print(f"{'Quaternions' :<12} | Count: {self.quaternions.shape[0]:<3} |  Shape: {self.quaternions.shape[1]}")
        print("==================================================")
    def __len__(self):
        return len(self.img_list)

    def __getitem__(self, item):
        # 1. read the depth image and (optional) validity mask.
        # NOTE: depth PNG is normalized 0–max_depth → 0–65535 (uint16). mask PNG is 0/255 (uint8).
        # Depth file:  <stem>.png    (e.g. img_42.png)
        # Mask file:   <stem>_m.png  (sibling, same basename + "_m"). If absent, mask = 1 everywhere.
        depth_path = self.img_list[item]
        depth = cv2.imread(depth_path, -1).astype(np.float32)
        depth = cv2.resize(depth, (self.width, self.height), interpolation=cv2.INTER_NEAREST) / 65535.0

        if self.in_channels >= 2:
            mask_path = depth_path[:-4] + "_m.png"
            # pinhole multicam has no mask files -> treat the whole frame as valid (mask = 1)
            mask_raw = cv2.imread(mask_path, -1) if os.path.exists(mask_path) else None
            if mask_raw is not None:
                mask_raw = cv2.resize(
                    mask_raw,
                    (self.width, self.height),
                    interpolation=cv2.INTER_NEAREST,
                )
            minimum_depth = float(
                cfg._data.get("depth_min_m", 0.04)
            ) / float(cfg["depth_max_m"])
            mask = valid_depth_mask(
                depth,
                mask_raw,
                threshold=int(cfg["depth_mask_threshold"]),
                minimum_depth=minimum_depth,
            )
            if self.mask_stress_ratio is not None:
                stress_settings = dict(self.mask_settings)
                stress_settings.update(
                    enabled=True,
                    probability=1.0,
                    dropout_ratio=[
                        float(self.mask_stress_ratio),
                        float(self.mask_stress_ratio),
                    ],
                )
                mask, _ = structured_mask_dropout(
                    mask,
                    stress_settings,
                    rng=np.random.default_rng(item),
                )
            elif self.mode == "train":
                if self._mask_rng is None:
                    worker = torch.utils.data.get_worker_info()
                    worker_seed = (
                        worker.seed if worker is not None else torch.initial_seed()
                    )
                    self._mask_rng = np.random.default_rng(
                        worker_seed % (2 ** 32)
                    )
                mask, _ = structured_mask_dropout(
                    mask, self.mask_settings, rng=self._mask_rng
                )
            depth = fill_invalid_depth(
                depth, mask, mode=self.mask_settings["fill_mode"]
            )
            mask = mask.astype(np.float32)
            image = np.stack([depth, mask], axis=0)  # [2, H, W]
        else:
            image = np.expand_dims(depth, axis=0)  # [1, H, W]

        # W: world frame; B/b: body frame
        # w: level with the ground but with the same orientation (yaw) as the body frame
        q_wxyz = self.quaternions[item, :]  # q: wxyz
        R_WB = R.from_quat([q_wxyz[1], q_wxyz[2], q_wxyz[3], q_wxyz[0]])
        euler_angles = R_WB.as_euler('ZYX', degrees=False)  # [yaw(z) pitch(y) roll(x)]
        R_Bw = R.from_euler('ZYX', [0, euler_angles[1], euler_angles[2]], degrees=False).inv()

        # 2. get random vel, acc in the direction of the quadrotor
        if self.mode == "valid":
            # Clean and all stress loaders must evaluate exactly the same
            # state/goal sample for a given image.
            random_state = np.random.get_state()
            np.random.seed(item)
            try:
                vel_w, acc_w = self._get_random_state()
                goal_w = self._get_random_goal(self.positions[item, 2])
            finally:
                np.random.set_state(random_state)
        else:
            vel_w, acc_w = self._get_random_state()
            goal_w = self._get_random_goal(self.positions[item, 2])
        vel_b, acc_b = R_Bw.apply(vel_w), R_Bw.apply(acc_w)

        # 3. generate random goal in front of the quadrotor
        goal_b = R_Bw.apply(goal_w)

        random_obs = np.hstack((vel_b, acc_b, goal_b)).astype(np.float32)
        rot_wb = R_WB.as_matrix().astype(np.float32)  # transform to rot_matrix in numpy is faster than using quat in pytorch
        # vel & acc & goal are in body frame, NWU, and no-normalization
        return image, self.positions[item], rot_wb, random_obs, self.map_idx[item]

    def _get_random_state(self):
        if self.speed_mixture:
            probabilities = np.asarray(
                [float(item[2]) for item in self.speed_mixture],
                dtype=np.float64,
            )
            probabilities /= probabilities.sum()
            bin_id = np.random.choice(len(self.speed_mixture), p=probabilities)
            speed_min, speed_max, _ = self.speed_mixture[bin_id]
            speed = np.random.uniform(float(speed_min), float(speed_max))
            yaw = np.random.uniform(-np.pi, np.pi)
            vz_fraction = np.clip(
                np.random.normal(0.0, self.vz_fraction_std),
                -self.vz_fraction_max,
                self.vz_fraction_max,
            )
            horizontal_fraction = np.sqrt(1.0 - vz_fraction ** 2)
            vel = speed * np.array([
                horizontal_fraction * np.cos(yaw),
                horizontal_fraction * np.sin(yaw),
                vz_fraction,
            ])
        elif self.vx_isotropic:
            # Isotropic horizontal velocity: vx, vy ~ N(0, std), vz ~ N(0, std_z).
            # Combined norm clamped to 1.2*vel_max to avoid outliers.
            while True:
                vel = self.vel_max * (self.v_mean + self.v_std * np.random.randn(3))
                if np.linalg.norm(vel) < 1.2 * self.vel_max:
                    break
        else:
            while True:
                vel = self.vel_max * (self.v_mean + self.v_std * np.random.randn(3))
                right_skewed_vx = -1
                while right_skewed_vx < 0:
                    right_skewed_vx = self.vel_max * np.random.lognormal(mean=self.vx_lognorm_mean, sigma=self.vx_logmorm_sigma, size=None)
                    right_skewed_vx = -right_skewed_vx + 1.2 * self.vel_max  # * 1.2 to ensure v_max can be sampled
                vel[0] = right_skewed_vx
                if np.linalg.norm(vel) < 1.2 * self.vel_max:
                    break

        acc = self._sample_acceleration()
        return vel, acc

    def _sample_acceleration(self):
        if self.acceleration_mixture:
            probabilities = np.asarray(
                [float(item[2]) for item in self.acceleration_mixture],
                dtype=np.float64,
            )
            probabilities /= probabilities.sum()
            bin_id = np.random.choice(
                len(self.acceleration_mixture), p=probabilities
            )
            minimum, maximum, _ = self.acceleration_mixture[bin_id]
            magnitude = np.random.uniform(float(minimum), float(maximum))
            while True:
                direction = self.a_std * np.random.randn(3)
                norm = np.linalg.norm(direction)
                if norm > 1e-9:
                    return magnitude * direction / norm

        while True:
            acc = self.acc_max * (
                self.a_mean + self.a_std * np.random.randn(3)
            )
            if np.linalg.norm(acc) < 1.2 * self.acc_max:
                return acc

    def _get_random_goal(self, current_height):
        goal_pitch_angle = np.random.normal(0.0, self.goal_pitch_std)
        if self.goal_yaw_uniform:
            goal_yaw_angle = np.random.uniform(-180.0, 180.0)
        else:
            goal_yaw_angle = np.random.normal(0.0, self.goal_yaw_std)
        goal_pitch_angle, goal_yaw_angle = np.radians(goal_pitch_angle), np.radians(goal_yaw_angle)
        goal_w_dir = np.array([np.cos(goal_yaw_angle) * np.cos(goal_pitch_angle),
                               np.sin(goal_yaw_angle) * np.cos(goal_pitch_angle), np.sin(goal_pitch_angle)])
        # 保持原版YOPO的近目标采样：10%概率把目标距离缩放到0～完整规划距离。
        random_near = np.random.rand()
        if random_near < 0.1:
            goal_w_dir = random_near * 10.0 * goal_w_dir
        horizontal_goal = self.goal_length * goal_w_dir
        horizontal_goal[2] = self.fixed_height - current_height
        return horizontal_goal

    def print_data(self):
        if self.speed_mixture:
            print("----------------- Sampling State --------------------")
            print("| Total speed mixture (m/s)                         |")
            for speed_min, speed_max, probability in self.speed_mixture:
                print(f"| {float(speed_min):>4.1f}~{float(speed_max):<4.1f} : "
                      f"{100.0 * float(probability):>5.1f}%"
                      f"{'':>29} |")
            print(f"| Horizontal yaw: Uniform(-180, 180) deg; "
                  f"|vz|/|v| <= {self.vz_fraction_max:.2f} |")
            print("| Acceleration remains non-zero Gaussian with norm cap |")
            print("-----------------------------------------------------")
            return

        v_lower = self.vel_max * (self.v_mean - 2 * self.v_std)
        v_upper = self.vel_max * (self.v_mean + 2 * self.v_std)
        if not self.vx_isotropic:
            import scipy.stats as stats
            p5 = self.vel_max * np.exp(stats.norm.ppf(0.05, loc=self.vx_lognorm_mean, scale=self.vx_logmorm_sigma))
            p95 = self.vel_max * np.exp(stats.norm.ppf(0.95, loc=self.vx_lognorm_mean, scale=self.vx_logmorm_sigma))
            v_lower[0] = max(-p95 + 1.2 * self.vel_max, 0)
            v_upper[0] = -p5 + 1.2 * self.vel_max

        a_lower = self.acc_max * (self.a_mean - 2 * self.a_std)
        a_upper = self.acc_max * (self.a_mean + 2 * self.a_std)

        print("----------------- Sampling State --------------------")
        print("| X-Y-Z | Vel 95% Range(m/s)  | Acc 95% Range(m/s2) |")
        print("|-------|---------------------|---------------------|")
        for i in range(3):
            print(f"|  {i:^4} | {v_lower[i]:^9.1f}~{v_upper[i]:^9.1f} |"
                  f" {a_lower[i]:^9.1f}~{a_upper[i]:^9.1f} |")
        print("-----------------------------------------------------")
        print(f"| Goal Pitch 90% (deg)        | {-self.goal_pitch_std * 2:^9.1f}~{self.goal_pitch_std * 2:^9.1f} |")
        print(f"| Goal Yaw   90% (deg)        | {-self.goal_yaw_std * 2:^9.1f}~{self.goal_yaw_std * 2:^9.1f} |")
        print("-----------------------------------------------------")

    def plot_sample_distribution(self):
        import matplotlib.pyplot as plt
        # ===== 采样 =====
        N = 10000
        goals = np.array([self._get_random_goal(self.fixed_height) for _ in range(N)])
        states = np.array([self._get_random_state() for _ in range(N)])
        vels = np.stack([s[0] for s in states])
        accs = np.stack([s[1] for s in states])

        x, y, z = goals[:, 0], goals[:, 1], goals[:, 2]
        yaw = np.degrees(np.arctan2(y, x))  # 水平角 [-180, 180]
        pitch = np.degrees(np.arctan2(z, np.sqrt(x ** 2 + y ** 2)))  # 垂直角 [-90, 90]

        fig, axs = plt.subplots(3, 3, figsize=(15, 10))

        # Goal方向角分布
        axs[0, 0].hist(yaw, bins=180)
        axs[0, 0].set_title("Goal Yaw Distribution")
        axs[0, 0].set_xlabel("Yaw (deg)")
        axs[0, 0].set_xlim([-60, 60])
        axs[0, 0].grid(True)

        axs[0, 1].hist(pitch, bins=90)
        axs[0, 1].set_title("Goal Pitch Distribution")
        axs[0, 1].set_xlabel("Pitch (deg)")
        axs[0, 1].set_xlim([-60, 60])
        axs[0, 1].grid(True)

        # Goal往图像投影分布(未考虑机体旋转)
        axs[0, 2].scatter(yaw, pitch, s=2, alpha=0.3)
        axs[0, 2].set_title("Goal Distribution in Image")
        axs[0, 2].set_xlabel("Yaw (deg)")
        axs[0, 2].set_ylabel("Pitch (deg)")
        axs[0, 2].set_xlim([-45, 45])
        axs[0, 2].set_ylim([-30, 30])
        axs[0, 2].grid(True)

        # Velocity分布
        for i, name in enumerate(['Vx', 'Vy', 'Vz']):
            axs[1, i].hist(vels[:, i], bins=100)
            axs[1, i].set_title(f"Velocity {name}")
            axs[1, i].grid(True)

        # Acceleration分布
        for i, name in enumerate(['Ax', 'Ay', 'Az']):
            axs[2, i].hist(accs[:, i], bins=100)
            axs[2, i].set_title(f"Acceleration {name}")
            axs[2, i].grid(True)

        plt.tight_layout()
        plt.show()


if __name__ == '__main__':
    # plot the random sample
    dataset = YOPODataset()
    dataset.plot_sample_distribution()

    # select the best num_workers
    max_workers = os.cpu_count()
    print(f"\n✅ cpu_count = {max_workers}")

    results = []
    for nw in range(0, max_workers + 1):
        data_loader = DataLoader(dataset, batch_size=16, shuffle=True, num_workers=nw)
        start = time.time()
        for i, _ in enumerate(data_loader):
            if i > 50:  # 只测前50个batch
                break
        torch.cuda.synchronize() if torch.cuda.is_available() else None
        elapsed = time.time() - start
        results.append((nw, elapsed))
        print(f"num_workers={nw}: {elapsed:.3f}s")

    best = min(results, key=lambda x: x[1])
    print(f"\n✅ 最优 num_workers = {best[0]}, 平均耗时={best[1]:.3f}s")
