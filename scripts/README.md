# YOPO 宿主机一键演示

当前可运行、训练父模型、研究候选和已清理策略的统一清单见
`docs/current_strategy_inventory.md`。

Planning acceleration分阶段训练使用
`scripts/train_planning_accel_candidate.sh`。`a14`从冻结的YOPO_55/e10与s30直接
分叉；`a16`和结构化加速度必须读取a14的机器可读promotion marker。已判退的
YOPO_64/S60不再阻塞独立的加速度尺度实验。

这些脚本在宿主机执行，默认使用本次Release发布的静态安全基线：

- 权重：`YOPO/saved/YOPO_55/epoch10.pth`
- 配置：`YOPO/config/x5_cruise15_18m_a12_mask_wc3.yaml`
- 仿真种子：`3`
- 水平深度：仿真与规划默认均为 `true/1`
- ROS master：`http://127.0.0.1:11320`

## 启动、检查与停止

```bash
cd /path/to/YOPO_360
bash scripts/start_demo.sh
bash scripts/demo_status.sh
bash scripts/stop_demo.sh
```

如ROS系统已经启动，只需单独打开RViz时使用：

```bash
# 默认连接仿真ROS master http://127.0.0.1:11320
bash scripts/start_rviz.sh

# 连接其他ROS master，例如实机默认端口
bash scripts/start_rviz.sh --master-uri http://127.0.0.1:11311
```

该入口只启动`YOPO/yopo.rviz`，不会启动roscore、Controller、Simulator或Planner；
检测到容器中已有RViz时不会重复启动。

当前定稿的 `YOPO_55/e10` 提供了简化入口，不再需要每次手写
`trial + epoch + config`。不带参数时等价于以下 33 Hz 命令：

```bash
bash scripts/start_yopo55_demo.sh

# 等价的完整命令：
bash scripts/start_demo.sh \
  --trial 55 --epoch 10 \
  --config x5_cruise15_18m_a12_mask_wc3.yaml
```

用 `15` 选择 15 Hz 深度输入对照档，等价于完整命令末尾增加
`--depth-fps 15`：

```bash
bash scripts/start_yopo55_demo.sh 15

# 等价的完整命令：
bash scripts/start_demo.sh \
  --trial 55 --epoch 10 \
  --config x5_cruise15_18m_a12_mask_wc3.yaml \
  --depth-fps 15
```

33 Hz 是当前仿真默认档；15 Hz 用于模拟 X5 实机相机帧率下的规划表现，
仍然是仿真演示，不代表真机飞行已获批准。简化脚本可继续附加
`--dry-run`、`--skip-build`、`--seed`、`--master-port`、
`--control-rate-hz` 和 `--max-tilt-deg`，但会拒绝覆盖已经绑定的策略和帧率。
状态检查和停止仍使用 `demo_status.sh` 与 `stop_demo.sh`。

控制器总倾角缺省值及软件安全硬上限均为 60°。`--max-tilt-deg` 可以进一步降低，
但不能设置为大于 60°；RViz Flight Status 以
`Tilt: 实际总倾角 / 配置上限` 的形式实时显示。

启动脚本会复用 `yopo360` 容器；容器不存在时，使用
`dzp_yopo:sim-u2004-noetic-py38`、GPU、host 网络以及当前 X11/Xauthority 自动创建。
默认执行 Controller 和 Simulator 的增量编译，然后在容器的 `yopo-demo` tmux 会话中
启动 roscore、控制器、传感器仿真、YOPO 和 RViz。

水平深度在三个入口保持默认开启：仿真节点默认为 `true`，规划器
`--leveled_depth` 默认为 `1`，训练数据生成器也默认生成重力水平深度。
只有复现旧的机体姿态深度数据时，才显式传入 `--body-attitude-depth`。

Simulator 的 `camera.max_depth_dist` 和 YOPO profile 的 `depth_max_m` 保持独立，
以便规划器脱离 Simulator 部署到真机。一键演示、训练和评估脚本启动前会自动比较
两者；不一致时直接拒绝运行，避免使用错误的深度归一化比例。

## Cruise-15 训练与评测

从仓库根目录启动或复用容器：

```bash
cd /path/to/YOPO_360
bash scripts/start_container.sh
```

首次分别训练无 Mask 增强对照组和结构化 Mask 主线。每条命令固定新增完整
10 epoch，不能传入5：

```bash
bash scripts/train_cruise15.sh control start
bash scripts/train_cruise15.sh mask start
```

只有上一个10-epoch节点生成了
`results/cruise15/promotion_epochN.json` 且其中 `promote=true`，才继续下一个
10 epoch；否则 `resume` 会拒绝运行。续训会恢复模型、AdamW、epoch和随机状态，
而不是只重新加载权重：

```bash
bash scripts/train_cruise15.sh mask resume
```

对应资产为：

- 对照：`YOPO_53` + `x5_cruise15_18m_a12_control.yaml`
- 主线：`YOPO_54` + `x5_cruise15_18m_a12_mask.yaml`

静态安全权重单变量实验：

```bash
# wc=3，从YOPO_54/e30独立微调10 epoch
bash scripts/train_static_safety_wc3.sh start

# 仅在promotion_static_wc3_epoch10.json允许时续训
bash scripts/train_static_safety_wc3.sh resume
```

本轮最佳诊断候选是`YOPO_55/e10 + x5_cruise15_18m_a12_mask_wc3.yaml`，
但10-seed静态无碰撞率只有90%，没有通过真机门槛，不是默认策略。

`wc=4`、低学习率分叉和20 m/s²规划加速度分支均已在闭环评估中判退，其专用配置、
checkpoint和启动入口已经清理，避免被误当成可用策略。

## 历史航迹与15/33/50 Hz运行档

规划器发布`/yopo_net/flight_path`（`nav_msgs/Path`），RViz的`Flight_Path`
Display默认显示整个节点会话中的历史航迹。以10 Hz采样、5 Hz发布，最多保留6000点。

深度帧直接触发推理和重规划，只允许15、33、50 Hz三个档位：

```bash
bash scripts/start_demo.sh \
  --trial 55 --epoch 10 \
  --config x5_cruise15_18m_a12_mask_wc3.yaml \
  --depth-fps 15
```

不存在独立的`--replan-fps`参数。每个可处理的深度帧推理一次，忙时直接丢弃旧帧
而不排队；RViz Performance显示实际深度输入率、重规划率、丢帧率和深度年龄。
频率默认值按运行环境分开，互不覆盖：

- 仿真：`scripts/start_demo.sh`默认33 Hz，也可显式选择15或50 Hz做对照。
- 实机：`scripts/start_real_planner.sh`固定按15 Hz检查输入并逐帧重规划。

实机入口不会启动或修改相机驱动，深度水平校准链路必须自行以15 Hz同步发布
`/depth_image`和`/depth_mask`。Planner不会限制启动时的实测频率，也不会把其他频率
二次抽样成15 Hz；它逐帧处理输入，并在实际频率偏离15 Hz超过10%时仅通过
`/yopo_net/flight_status`显示WARN。启动实机Planner：

```bash
cd /path/to/YOPO_360

# 先启动实机ROS master、X5深度水平校准、VINS和飞控，再执行：
bash scripts/start_real_planner.sh

# 如需在地面站同时显示RViz：
bash scripts/start_real_planner.sh --rviz

# 只停止实机Planner/RViz，不停止相机、VINS、飞控和容器：
bash scripts/stop_real_planner.sh
```

默认实机话题为`/vins_estimator/imu_propagate`、`/depth_image`、
`/depth_mask`和`/so3_control/pos_cmd`，均可通过脚本参数覆盖。15 Hz运行约定不表示
当前模型已经获得15 m/s真机安全批准，仍需通过下述完整验收矩阵。

## 当前到达判定与净空

当前发布代码没有`APPROACH`、`GOAL_STOPPING`、`GOAL_HOLD`或
`NEAR_GOAL_SAFE_STOP`状态机。Planner使用原YOPO语义：目标距离严格小于
`arrival_distance_m`（默认4 m）时标记`ARRIVED`并停止继续规划。该判定没有额外要求
实际速度降到某个阈值或持续保持一段时间，因此不能把“进入到达半径”解释为精确停稳。
密集近目标连续性训练属于已判退实验，结论见
`docs/near_goal_continuity_experiment.md`。

X5安全配置将`d0=1.2 m`明确拆为0.6 m机体半径与0.6 m期望余量。评测中的
`minimum_center_to_obstacle_m`是机体中心至障碍物表面距离，真正机体外表面净空是
`minimum_surface_clearance_m = minimum_center_to_obstacle_m - 0.6 m`。
当前网络学习的是软ESDF代价，没有运行时硬障碍膨胀。

Planner和Controller仍对发出的加速度指令做25 m/s²硬限幅；任何后续高速模型的晋级
要求仍为实际加速度P95不超过20 m/s²且最大值不超过25 m/s²。

保守清理会先生成包含SHA256的清单，再只删除清单中的失败/冗余权重：

```bash
/usr/bin/python3 tools/checkpoint_cleanup.py \
  --output results/cruise15/checkpoint_cleanup_manifest.json \
  --execute
```

运行三类场景、每类10个seed、每次60秒的正式矩阵：

```bash
bash scripts/eval_cruise15.sh 54 10 x5_cruise15_18m_a12_mask.yaml
```

结果按频率隔离保存在
`results/cruise15/YOPO_54/epoch10/depth15hz/`等目录。评测必须等到规划器状态
topic上线，并记录稳态速度、真实激光净空、碰撞、加速度、jerk和P95延迟。
脚本还会确定性评测 clean 与10%/20%/30%结构空洞集；正式 `--check`
缺少这两份离线报告时会失败，未知碰撞状态也不会被算作成功。

训练或评测完成后停止容器：

```bash
bash scripts/stop_demo.sh
bash scripts/stop_container.sh
```

如还要删除容器（仓库、权重和结果不会被删除）：

```bash
bash scripts/stop_container.sh --remove
```

如果构建产物已经是最新的，可以使用：

```bash
bash scripts/start_demo.sh --skip-build
```

只检查参数和文件，不改变 Docker 或 ROS 状态：

```bash
bash scripts/start_demo.sh --dry-run
```

运行日志位于 `logs/demo/<timestamp>/`。需要查看各节点终端时：

```bash
docker exec -it yopo360 tmux attach -t yopo-demo
```

按 `Ctrl-b` 再按 `d` 可退出 tmux 而不停止演示。

## 切换策略

权重文件本身不保存配套的运行配置。因此切换策略时，必须一起确认：

1. `--trial`：对应 `YOPO/saved/YOPO_<trial>/`
2. `--epoch`：对应目录下的 `epoch<epoch>.pth`
3. `--config`：该 checkpoint 训练时使用的 `YOPO/config/` 配置

早期E4历史对照（权重不随本次Release发布）：

```bash
bash scripts/start_demo.sh \
  --trial 52 --epoch 5 --config x5_level_18m_a12.yaml
```

严格 YOPO_36 基线：

```bash
bash scripts/start_demo.sh \
  --trial 36 --epoch 20 --config traj_opt.yaml
```

不要只更换 `.pth` 而保留另一模型的配置。至少需要保持输入通道、图像尺寸、特征格、
相机模型、训练速度/加速度和规划范围一致，否则权重可能能够加载，但输出尺度并不可信。

完整参数：

```text
--trial N
--epoch N
--config FILE
--seed N
--master-port N
--depth-fps 15|33|50
--skip-build
--dry-run
```

如需使用不同容器或镜像：

```bash
YOPO_CONTAINER_NAME=my-yopo \
YOPO_CONTAINER_IMAGE=ghcr.io/cn-ryw/yopo:sim-u2004-noetic-py38 \
bash scripts/start_demo.sh
```

## 常见问题

- `checkpoint does not exist`：确认 `YOPO/saved/YOPO_N/epochM.pth` 在宿主机存在。
- `ROS master is already responding`：先停止旧演示，或通过 `--master-port` 换一个端口。
- RViz 无法连接 X11：确认宿主机的 `DISPLAY`、`XAUTHORITY` 可用；已有容器还需确认创建时
  挂载了 `/tmp/.X11-unix` 和 Xauthority。
- Topic 长时间未就绪：运行 `bash scripts/demo_status.sh`，并检查对应时间戳目录中的
  `controller.log`、`sensor.log` 或 `planner.log`。
