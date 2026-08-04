# YOPO-360 X5 Cruise-15

面向X5全景深度相机、15 m/s巡航研究和ROS 1仿真的YOPO-360工程分支。

本版本以
[`zwhhhhh9/YOPO_360:velocity_15ms@d817c7a`](https://github.com/zwhhhhh9/YOPO_360/tree/velocity_15ms)
为唯一对比基线，补齐了X5重力水平深度、Depth+Mask训练、逐帧重规划、200 Hz控制、
RViz诊断、可恢复训练和可复现安全评测。

> **安全状态：仿真和接口研究基线，尚未批准15 m/s真机高速飞行。**
>
> 当前发布策略YOPO_55/e10在静态10-seed实验中的无碰撞率为90%，低于预设95%门槛；
> 当前到达判定也没有停稳状态机。请先完成系留低速和分级真机验收。

![YOPO_55静态安全权重消融](docs/assets/yopo55_safety_summary.svg)

图中YOPO_55/e10相对父模型把无碰撞率从60%提高到90%，但仍未越过95%发布门槛。
图表由`tools/generate_readme_figure.py`从
`results/cruise15/static_safety_wc_summary.json`生成。

## 这一版改了什么

完整逐项说明、代码落点和验证证据见
[完整中文改动清单](docs/CHANGELOG_zh-CN.md)。

### 核心修改

| 核心项 | 为什么改 | 实际效果 |
|---|---|---|
| X5重力水平ERP深度 | 高速roll/pitch会改变机体姿态深度的地平线语义 | 训练、仿真和Planner统一使用yaw-only水平深度 |
| Depth+Mask双通道 | ERP拼接和实机空洞不能作为正常深度 | 无效区按统一阈值屏蔽并填充，不向网络泄漏残留深度 |
| Cruise-15训练契约 | 10 m/8 m/s²基线前瞻不足 | 发布配置为16 m/s容量、18 m规划距离、12 m/s²尺度 |
| 结构化Mask增强 | 全白仿真Mask不能代表实机成片失效 | 训练生成跨ERP接缝空洞，验证使用确定性10/20/30%故障集 |
| 完整Checkpoint恢复 | 旧权重不含优化器、RNG和数据来源 | 续训恢复全部状态并校验配置/数据指纹 |
| 深度逐帧重规划 | 输入频率和重规划频率原本容易混淆 | 支持15/33/50 Hz，每个可处理深度帧推理一次，忙时不排队 |
| 200 Hz控制与安全限幅 | 控制频率、加速度和总倾角缺少统一契约 | Planner/Controller默认200 Hz，25 m/s²加速度硬限幅、60°总倾角上限 |
| 安全损失和净空口径 | 增大单指数`r`会削弱近场代价 | 保留近场项的双尺度研究可复现；普通YOPO_55默认关闭远场附加项 |

### 重点修改

- RViz新增`Goal3DTool`，向`/yopo/goal_3d`发布目标。
- RViz新增固定`Flight Status`面板，显示速度、姿态、规划参数、深度/重规划频率、
  丢帧、推理和总延迟。
- Planner发布`/yopo_net/flight_path`，保存整个节点会话的实际飞行航迹。
- 增加Docker一键演示、实机Planner独立入口、训练分段门控、30-run闭环矩阵和
  SHA验证清理工具。
- 增加Mask、Checkpoint、运行频率、航迹、加速度混合和安全损失单元测试。

### 必须明确的边界

- Goal3D的z值只改变`fixed_height`规划平面，**不是完全自由3D规划**。
- 当前Planner在目标距离严格小于`arrival_distance_m`时标记`ARRIVED`，
  **没有**`APPROACH / GOAL_STOPPING / GOAL_HOLD / NEAR_GOAL_SAFE_STOP`状态机。
- 仿真碰撞由LiDAR点云计算的机体表面净空`<=0`推断，**不是物理接触topic**。
- 15/33/50 Hz是深度和重规划档位；200 Hz是轨迹命令与SO3控制频率，两者不是一回事。
- YOPO_55是本次发布的静态安全基线，不应宣传为已通过真机高速验收的“最终最好模型”。

## 目录和数据流

```text
X5/Simulator ERP depth + mask
              │
              ▼
  YOPO Planner（每个可处理深度帧推理一次）
              │  /so3_control/pos_cmd @ 200 Hz
              ▼
  NetworkControl（加速度/总倾角限幅）
              │
              ▼
      仿真动力学或真实飞控

诊断：/yopo_net/flight_status ──► RViz Flight Status
航迹：/yopo_net/flight_path   ──► RViz Path
目标：RViz Goal3DTool         ──► /yopo/goal_3d
```

主要目录：

| 目录 | 内容 |
|---|---|
| `YOPO/` | 网络、训练、Planner、配置和单元测试 |
| `Simulator/` | CUDA随机环境、水平深度、Mask和LiDAR仿真 |
| `Controller/` | SO3控制、动力学仿真和RViz插件 |
| `scripts/` | 宿主机Docker演示、实机Planner、训练和评测入口 |
| `tools/` | 闭环监控、汇总、晋级、清理和图表工具 |
| `docs/` | 中文改动、模型卡、实验记录和后续计划 |
| `results/` | 可复核的JSON/CSV结果；逐run原始日志不进入Git |

## 快速开始（从零到运行）

以下从 `git clone` 开始，到仿真 demo 跑通，共 5 步。所有命令在宿主机仓库根目录执行。

### 前置条件

- **操作系统**：Ubuntu 20.04（ROS Noetic 原生环境），或可运行 Docker 的 Linux x86_64 主机
- **GPU**：NVIDIA GPU + [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
- **Docker**：19.03 或更高版本（`docker --version` 确认）
- **磁盘**：Docker 镜像约 23 GB，checkpoint 约 100 MB，构建产物约 2 GB

### 第1步：克隆仓库

```bash
git clone https://github.com/cn-ryw/YOPO_360_X5_PR.git
cd YOPO_360_X5_PR
```

如果网络受限，可以使用镜像或 `--depth 1` 浅克隆。

### 第2步：获取 Docker 镜像

项目依赖预构建镜像 `dzp_yopo:sim-u2004-noetic-py38`（约 23 GB），镜像内含 ROS Noetic、CUDA 12.8、Python 3.10 venv 及编译 Catkin 工作空间所需的全部系统依赖。

**方式A — 如果你已有该镜像**（从同事/内部存储获取）：

```bash
docker load < dzp_yopo_sim-u2004-noetic-py38.tar.gz
```

**方式B — 从上游 YOPO Dockerfile 构建**：

镜像由 YOPO 上游仓库的 `docker/simulation.dockerfile` 构建。获取该 Dockerfile 后执行：

```bash
docker build -f docker/simulation.dockerfile \
  -t dzp_yopo:sim-u2004-noetic-py38 \
  --network=host .
```

> 上游 YOPO 仓库地址：<https://github.com/TJU-Aerial-Robotics/YOPO>

**方式C — 使用其他兼容镜像**：

如果你有自己的 ROS Noetic + CUDA Docker 镜像，设置环境变量即可：

```bash
export YOPO_CONTAINER_IMAGE=your-image:your-tag
bash scripts/start_demo.sh
```

镜像需满足以下条件：
- **操作系统**：Ubuntu 20.04
- **ROS**：Noetic，安装在 `/opt/ros/noetic/`
- **CUDA**：容器内 `nvidia-smi` 可执行
- **Python**：3.8+，建议使用 venv 位于 `/opt/venv/bin/python`
- **依赖**：Catkin、OpenCV、PCL、Eigen 等 ROS 仿真常用库

确认镜像存在：

```bash
docker images dzp_yopo:sim-u2004-noetic-py38
```

> **Docker 新手？** 参考官方教程：
> - [Docker 安装指南](https://docs.docker.com/engine/install/)
> - [NVIDIA Container Toolkit 安装](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
> - [Dockerfile 参考文档](https://docs.docker.com/reference/dockerfile/)

### 第3步：下载发布权重（必须）

YOPO_55/epoch10 是本次唯一发布的策略，训练、仿真和评测均以它为准。

```bash
gh release download x5-yopo55-e10-20260729 \
  --repo cn-ryw/YOPO_360_X5_PR \
  --pattern 'YOPO_55_epoch10_x5_cruise15.tar.gz'

tar -xzf YOPO_55_epoch10_x5_cruise15.tar.gz
mkdir -p YOPO/saved/YOPO_55
cp YOPO_55_epoch10_x5_cruise15/epoch10.pth \
  YOPO/saved/YOPO_55/epoch10.pth

# 校验
sha256sum YOPO/saved/YOPO_55/epoch10.pth
```

期望 SHA256：<br>
`4b5f85f22ef26d0230f6b15000eb010bbb0b8f6c46d4bd573491e81a6b7711b6`

也可从 Release 网页手动下载：<br>
<https://github.com/cn-ryw/YOPO_360_X5_PR/releases/tag/x5-yopo55-e10-20260729>

### 第4步：预检查（dry-run）

不启动 Docker 和 ROS，只校验路径和参数：

```bash
bash scripts/start_demo.sh --dry-run
```

预期输出（截取关键部分）：

```text
policy     : YOPO_55/epoch10.pth
config     : x5_cruise15_18m_a12_mask_wc3.yaml
leveled    : true (simulator and planner)
depth rate : 33 Hz
control rate: 200 Hz
tilt cap   : 60 deg
```

如果报 `checkpoint does not exist`，返回第3步下载权重。<br>
如果报 `config does not exist`，确认当前目录是 `YOPO_360_X5_PR` 仓库根目录。<br>
如果报 `docker is not installed`，返回前置条件安装 Docker。

### 第5步：运行

```bash
bash scripts/start_demo.sh
```

**发生了什么？** 脚本会自动：

1. 创建/复用 Docker 容器 `yopo360`（GPU、host 网络、挂载仓库到 `/workspace/YOPO`）
2. 增量构建 Controller + Simulator（catkin_make）
3. 在容器内启动 5 窗口 tmux 会话：
   - `roscore` — ROS master（端口 11320）
   - `controller` — SO3 飞行控制器 @ 200 Hz
   - `sensor` — CUDA 传感器仿真（ERP 全景深度 + Mask + LiDAR）@ 33 Hz
   - `planner` — YOPO 网络推理 + 轨迹插值
   - `rviz` — RViz 可视化（深度图、点云、候选轨迹、飞行路径、状态面板）

终端会阻塞等待所有节点就绪。就绪后显示：

```text
YOPO demo is ready.
  Policy : YOPO_55/epoch10.pth
  Config : x5_cruise15_18m_a12_mask_wc3.yaml
  Rates  : depth=33 Hz, control=200 Hz, replanning is depth-driven
  Tilt   : controller cap=60 deg
```

现在用 **RViz 的 `Goal3DTool`**（顶部工具栏）点击地图发布目标点，无人机会自动起飞并向目标飞行。

> **注意**：默认目标点为 `(0, 0, 0.8)`，即起飞后在原点悬停等待。没有发布目标时无人机不会移动。

#### 跳过构建（如果已是最新）

```bash
bash scripts/start_demo.sh --skip-build
```

#### 以 15 Hz 运行（模拟 X5 实机深度频率）

```bash
bash scripts/start_demo.sh --depth-fps 15
```

### 检查与停止

```bash
# 查看运行状态
bash scripts/demo_status.sh

# 停止所有节点（保留容器）
bash scripts/stop_demo.sh

# 进入容器查看各节点终端
docker exec -it yopo360 tmux attach -t yopo-demo
```

### 一键复用（已下载权重后）

```bash
bash scripts/start_yopo55_demo.sh       # 33 Hz（默认）
bash scripts/start_yopo55_demo.sh 15    # 15 Hz（模拟实机频率）
bash scripts/start_yopo55_demo.sh 15 --skip-build
```

## 环境

### 宿主机

- Ubuntu 20.04（推荐）或可运行 Docker 的 Linux x86_64
- NVIDIA GPU + [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html)
- Docker 19.03+

### Docker 镜像

项目预构建镜像：`dzp_yopo:sim-u2004-noetic-py38`（约 23 GB）

镜像基于 Ubuntu 20.04，内含：ROS Noetic、CUDA 12.8、Python 3.10 venv（`/opt/venv/bin/python`），
以及编译 Catkin 工作空间所需的全部系统依赖。

镜像获取方式详见 [快速开始 → 第2步](#第2步获取-docker-镜像)。

确认：`docker images dzp_yopo:sim-u2004-noetic-py38`

仓库不包含以下本地大资产：

- `dataset_x5_level/`
- Controller/Simulator构建目录
- 失败和研究候选checkpoint
- 每次ROS运行的原始日志

## 下载发布策略

本次只发布：

```text
YOPO_55/epoch10
SHA256 4b5f85f22ef26d0230f6b15000eb010bbb0b8f6c46d4bd573491e81a6b7711b6
配置   YOPO/config/x5_cruise15_18m_a12_mask_wc3.yaml
```

> 下载命令和校验步骤见上方 [快速开始 → 第3步](#第3步下载发布权重必须)。

详细来源和边界见[YOPO_55中文模型卡](docs/MODEL_YOPO55_zh-CN.md)。

Release网页：

<https://github.com/cn-ryw/YOPO_360_X5_PR/releases/tag/x5-yopo55-e10-20260729>

## 快速演示

所有命令从仓库根目录执行。首次使用请先完成上方的[快速开始](#快速开始从零到运行)。

只检查文件和参数，不改变Docker或ROS状态：

```bash
bash scripts/start_demo.sh --dry-run
```

启动默认仿真（YOPO_55/e10, Cruise-15, 33 Hz 深度, 200 Hz 控制, 60° 倾角上限）：

```bash
bash scripts/start_demo.sh
```

显式指定全部策略参数：

```bash
bash scripts/start_demo.sh \
  --trial 55 \
  --epoch 10 \
  --config x5_cruise15_18m_a12_mask_wc3.yaml \
  --depth-fps 33 \
  --control-rate-hz 200 \
  --max-tilt-deg 60
```

检查与停止：

```bash
bash scripts/demo_status.sh
bash scripts/stop_demo.sh
```

查看容器中的各节点终端：

```bash
docker exec -it yopo360 tmux attach -t yopo-demo
```

如果构建产物已经是最新的：

```bash
bash scripts/start_demo.sh --skip-build
```

详细脚本说明见[scripts/README.md](scripts/README.md)。

## 实机Planner接口

实机入口只启动Planner，可选RViz；不会启动、停止或修改相机驱动、VINS和飞控：

```bash
# 先启动实机ROS master、X5水平深度/Mask、VINS和飞控
bash scripts/start_real_planner.sh

# 同时打开RViz
bash scripts/start_real_planner.sh --rviz

# 只停止Planner/RViz
bash scripts/stop_real_planner.sh
```

默认话题：

| 数据 | 话题 |
|---|---|
| NWU里程计 | `/vins_estimator/imu_propagate` |
| ERP深度 | `/depth_image` |
| ERP有效Mask | `/depth_mask` |
| 轨迹命令 | `/so3_control/pos_cmd` |

实机模式期望15 Hz深度输入并逐帧重规划；输入偏离15 Hz超过10%时只在Flight Status中
告警，不会对相机二次抽样。该入口存在不代表模型已经获准真机高速飞行。

## ROS与CLI接口

### ROS话题

| 话题 | 类型 | 方向 | 含义 |
|---|---|---|---|
| `/yopo/goal_3d` | `geometry_msgs/PoseStamped` | 输入 | RViz三维目标；z修改固定高度平面 |
| `/yopo_net/flight_status` | `diagnostic_msgs/DiagnosticArray` | 输出 | 飞行、规划和性能诊断 |
| `/yopo_net/flight_path` | `nav_msgs/Path` | 输出 | 整个节点会话实际航迹 |
| `/so3_control/pos_cmd` | `quadrotor_msgs/PositionCommand` | 输出 | 200 Hz轨迹命令 |

### Planner主要参数

```text
--runtime-mode simulator|real
--expected-depth-fps 15|33|50
--odom-topic TOPIC
--depth-topic TOPIC
--mask-topic TOPIC
--ctrl-topic TOPIC
--control-rate-hz HZ
--visualize 0|1
```

不存在独立`--replan_fps`；重规划由每个可处理深度帧直接触发。

### Controller主要参数

| 参数 | 默认值 | 含义 |
|---|---:|---|
| `control_rate_hz` | 200 | SO3控制目标频率 |
| `max_acc_norm` | 25 m/s² | 加速度命令硬上限 |
| `max_tilt_deg` | 60° | 相对世界z轴的总倾角上限，软件不允许大于60° |

## 训练

首次启动/复用容器：

```bash
bash scripts/start_container.sh
```

Cruise-15无Mask对照与Mask主线：

```bash
bash scripts/train_cruise15.sh control start
bash scripts/train_cruise15.sh mask start
```

继续训练前必须存在上一阶段`promote=true`的机器可读marker：

```bash
bash scripts/train_cruise15.sh mask resume
```

静态安全`wc=3`实验：

```bash
bash scripts/train_static_safety_wc3.sh start
```

Checkpoint会保存模型、优化器、epoch、RNG、配置快照、父权重SHA和数据集指纹。
默认禁止覆盖已有输出。失败或未晋级候选不应继续消耗训练资源。

## 关键调参

配置位于`YOPO/config/*.yaml`。YOPO_55发布配置是
`x5_cruise15_18m_a12_mask_wc3.yaml`。

| 参数 | YOPO_55 | 含义与注意事项 |
|---|---:|---|
| `cruise_target_mps` | 15.0 | 任务巡航目标，不保证每个场景都达到 |
| `velocity` / `vel_max_train` | 16.0 | 网络训练/规划速度容量 |
| `radio_range` | 9.0 | 最大末端距离为`2×radio_range=18 m` |
| `acc_max_train` | 12.0 | 规划/训练加速度尺度，不是Controller硬上限 |
| `depth_max_m` | 20.0 | Planner深度裁剪；与18 m规划范围只剩2 m余量 |
| `wc` | 3.0 | 静态安全损失权重；4.0实验反而退化 |
| `vehicle_radius_m` | 0.60 | 计算机体表面净空的半径 |
| `safety_margin_m` | 0.60 | 期望安全余量 |
| `d0` | 1.20 | 机体半径加安全余量 |
| `r` | 0.60 | 近场指数安全损失尺度 |
| `safety_far_weight` | 0.0 | 发布策略关闭远场附加项 |
| `safety_loss_eval_points` | 30 | 60点单变量实验未晋级 |
| `arrival_distance_m` | 4.0 | 严格小于该距离即ARRIVED；没有停稳条件 |

调参原则：

1. 权重和配置必须配套，不能只换`.pth`。
2. `Simulator camera.max_depth_dist`与YOPO `depth_max_m`必须一致。
3. 先做单变量实验，并使用promotion marker决定是否训练下一阶段。
4. 必须同时看碰撞/净空、到达、速度、加速度、jerk、延迟和深度故障集。
5. 任何真机提速都应按系留低速、10、12、15 m/s逐级放行。

## 评测

单候选：

```bash
bash tools/eval_x5_candidate.sh \
  x5_cruise15_18m_a12_mask_wc3.yaml \
  55 10 60 11320 0 sparse 33 60 200
```

完整30-run矩阵：

```bash
bash scripts/eval_cruise15.sh \
  55 10 x5_cruise15_18m_a12_mask_wc3.yaml
```

评测记录：

- Goal发布后的稳态速度和到达；
- 中心至障碍物距离、机体表面净空和推断碰撞；
- 实际/命令加速度、jerk和总倾角；
- 深度输入率、重规划率、丢帧、深度年龄、推理和总延迟；
- clean与固定10/20/30% Mask故障离线损失。

未知碰撞不会被计为成功。原始逐run ROS日志保留在本机，Git只存结构化JSON/CSV和必要
训练证据。

## 当前结果

### 静态安全权重

| 模型 | `wc` | 无碰撞率 | 稳态均速 | 结论 |
|---|---:|---:|---:|---|
| YOPO_54/e30 | 2 | 60% | 15.134 m/s | 父模型 |
| **YOPO_55/e10** | **3** | **90%** | **15.069 m/s** | 本次发布基线，仍低于95% |
| YOPO_56/e10 | 4 | 66.7% | 14.906 m/s | 判退 |

### 远场安全研究

YOPO_62/e5相对YOPO_55/e10把平均绕行起点从11.09 m提前到12.73 m，障碍场景无碰撞
到达率从70%提高到75%，但仍未达到95%；最大瞬时加速度、净空和Mask故障指标也没有
全部通过。因此YOPO_62只保留在本地作为研究资产，本次不发布其权重。

### 频率

- 33 Hz历史静态10-seed：YOPO_55无碰撞9/10、到达9/10。
- 50 Hz历史静态10-seed：无碰撞10/10、到达9/10，但出现一次里程计差分加速度异常。
- 15 Hz是X5实机接口验收档位，现有证据不足以批准15 m/s真机飞行。

## 文档

| 文档 | 内容 |
|---|---|
| [完整改动清单](docs/CHANGELOG_zh-CN.md) | 核心、重点、配套修改及代码证据 |
| [YOPO_55模型卡](docs/MODEL_YOPO55_zh-CN.md) | 权重身份、配置、结果、下载和边界 |
| [脚本指南](scripts/README.md) | Docker演示、实机Planner、训练和评测 |
| [当前策略清单](docs/current_strategy_inventory.md) | 发布、研究、父节点和已清理策略 |
| [Cruise-15与Mask训练](docs/cruise15_mask_training.md) | 训练、续训、`wc`、频率和A20实验 |
| [远场安全实验](docs/far_obstacle_safety_experiment.md) | 单/双尺度安全损失和30-run结果 |
| [近目标连续性失败实验](docs/near_goal_continuity_experiment.md) | 课程训练判退原因 |
| [倾角和加速度优化](docs/tilt_and_acceleration_optimization.md) | 60°、S60和a14消融 |
| [下一阶段计划](docs/next_avoidance_speed_plan.md) | 尚未实施的提速与安全验证 |

## 常见问题

### Docker

**`docker: command not found`**

安装 Docker：<https://docs.docker.com/engine/install/ubuntu/>

**`docker: Got permission denied`**

将当前用户加入 docker 组：`sudo usermod -aG docker $USER`，然后重新登录。

**`Cannot connect to the Docker daemon`**

```bash
sudo systemctl start docker
sudo systemctl enable docker  # 开机自启
```

**`Unknown runtime specified: nvidia` 或 GPU 不可见**

安装 NVIDIA Container Toolkit：<br>
<https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/latest/install-guide.html>

确认：`docker run --rm --gpus all nvidia/cuda:12.8.0-base-ubuntu20.04 nvidia-smi`

**容器已存在但挂载路径不对**

```bash
docker rm -f yopo360
bash scripts/start_demo.sh   # 自动重建
```

### Checkpoint

**`checkpoint does not exist: YOPO/saved/YOPO_55/epoch10.pth`**

未下载权重。执行[快速开始 → 第3步](#第3步下载发布权重必须)。注意解压后 `epoch10.pth` 必须位于 `YOPO/saved/YOPO_55/` 目录下。

**SHA256 不匹配**

下载文件损坏。删除后重新下载。如多次失败，尝试从 Release 网页手动下载。

### 仿真

**RViz 窗口不显示或黑屏**

宿主机需允许 Docker 访问 X11：

```bash
xhost +local:docker
```

如果使用 Wayland，可能需要 `export QT_QPA_PLATFORM=xcb`。

**无 GPU 时强制 CPU 运行**

不推荐（性能极差），但如果必须：
编辑 `scripts/start_demo.sh`，将 `--gpus all` 移除，并设置 `export CUDA_VISIBLE_DEVICES=""`。

**`rostopic list` 无输出 / ROS master 连不上**

确认容器在运行：`docker ps | grep yopo360`。进入容器检查：

```bash
docker exec -it yopo360 bash
source /opt/ros/noetic/setup.bash
rostopic list
```

**无人机起飞后不移动**

未发布目标点。在 RViz 中使用 `Goal3DTool`（顶部工具栏第二个图标）点击地图。

### 构建

**catkin_make 失败**

常见原因：ROS 环境未 source、依赖缺失、磁盘空间不足。

```bash
docker exec -it yopo360 bash -lc "
  source /opt/ros/noetic/setup.bash
  cd /workspace/YOPO/Controller && catkin_make -j1
  cd /workspace/YOPO/Simulator && catkin_make -j1
"
```

`-j1` 单线程构建可以看到完整错误信息。

### 端口冲突

**`TCP port 11320 is already in use`**

有其他进程占用该端口。使用 `--master-port` 指定其他端口：

```bash
bash scripts/start_demo.sh --master-port 11321
```

注意：此时 RViz 独立入口也需要指定对应端口。

## 来源与致谢

本项目建立在以下工作之上：

- [zwhhhhh9/YOPO_360 `velocity_15ms`](https://github.com/zwhhhhh9/YOPO_360/tree/velocity_15ms)：
  本版直接对比和继续开发的YOPO-360 15 m/s基线。
- [TJU-Aerial-Robotics/YOPO](https://github.com/TJU-Aerial-Robotics/YOPO)：
  原始YOPO代码、仿真、控制器、硬件资料和说明。
- Lu等，
  [You Only Plan Once: A Learning-Based One-Stage Planner With Guidance Learning](https://ieeexplore.ieee.org/document/10528860)，
  IEEE Robotics and Automation Letters, 2024。
- 相关改进方向参考
  [YOPOv2-Tracker](https://arxiv.org/abs/2505.06923)。

感谢YOPO原作者、YOPO-360维护者及所有参与仿真、训练和飞行平台协作的贡献者。本仓库
继续遵循原项目许可证；引用本项目结果时，也请同时引用原YOPO论文和对应上游仓库。

```bibtex
@article{YOPO,
  title={You Only Plan Once: A Learning-based One-stage Planner with Guidance Learning},
  author={Lu, Junjie and Zhang, Xuewei and Shen, Hongming and Xu, Liwen and Tian, Bailing},
  journal={IEEE Robotics and Automation Letters},
  year={2024},
  publisher={IEEE}
}
```
