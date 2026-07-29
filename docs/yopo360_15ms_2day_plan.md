# YOPO-360 X5 / 15 m/s 两天执行计划

## 目标与不做事项

目标是在 `velocity_15ms@d817c7a` 上，用两天完成 X5 水平深度、RViz 3D 目标交互、
15 m/s 参数消融、训练和小规模闭环筛选。

明确不做：

- 不改原有地板/天花板或高度代价；保留 `fixed_height=0.8`、`wh=20` 和 `HeightLoss`。
- 不做大规模网络架构创新。
- 不把 RViz 3D 目标误述为完全自由 3D 规划。
- 不以旧 YOPO_17/18/19/1 代替 YOPO_36 基线。
- 不在没有碰撞事件的条件下报告“无碰撞成功率”。

## 第一天：可重复基线与最小迁移

### 阶段 A：归档和环境验证

1. 从上游提交 `d817c7a` 创建独立 worktree 和分支。
2. 保持原项目分支不动。
3. 建立 `yopo360` 容器，验证 RTX 5070 Ti、PyTorch 2.8 + CUDA 12.8、
   ROS Python 3.8 与 YOPO Python 3.10。
4. 校验 YOPO_36 epoch20 的 SHA256，并完成 `[1,2,192,384]` 前向 smoke test。

### 阶段 B：水平深度和 RViz

1. 仿真深度相机增加 yaw-only 水平模式，LiDAR 保持完整姿态。
2. 数据生成器增加 `--leveled-depth` 和禁止覆盖的 `--output`。
3. 在线规划坐标系与水平深度一致。
4. 加入 Goal3DTool 和关键状态 Marker。
5. 编译 Controller、Simulator，并分别进行深度 topic、3D goal 与 Marker smoke test。

### 阶段 C：数据与候选

1. 生成 25,000 对 192×384 水平深度/掩码。
2. 所有模型由 YOPO_36 epoch20 初始化，每个候选先训练 5 epoch。
3. 候选矩阵：

| 编号 | 范围 | 加速度 | 速度采样 | trial | 目的 |
|---|---:|---:|---|---:|---|
| E0 | 10 m | 8 m/s² | 基线 | 36 | 严格基线 |
| E1 | 10 m | 8 m/s² | 基线 | 47 | 水平数据诊断，不作为最终对比 |
| E2 | 16 m | 12 m/s² | 高速混合 | 50 | 中等前瞻 |
| E3 | 18 m | 15 m/s² | 高速混合 | 51 | 激进加速度 |
| E4 | 18 m | 12 m/s² | 高速混合 | 52 | 同范围加速度消融 |
| E5 | 由 E4 决定 | 由 E4 决定 | 高速混合 | 待定 | 仅在安全指标充分时追加 |

12 m/a10 与 14 m/a12 作为训练损失趋势的中间检查，不占用闭环主矩阵。

## 第二天：公平闭环筛选与收口

### 评估协议

- seeds：3、4、5。
- 每次 10 秒，相同 maze、静态/动态柱体数量、50 m 目标。
- 所有候选启用水平深度。
- `goal_reached := 最终目标距离 <= 2 m`。
- 巡航样本：水平位移大于 2 m 且目标距离大于 5 m。
- 记录巡航速度、峰值速度、峰值加速度、峰值 jerk、最终目标距离、行程、
  网络延迟和可获得的静态点云净空。
- 当前没有碰撞 topic，碰撞字段必须记为 `UNKNOWN`。

### 决策门

候选必须同时满足以下方向性条件，才能进入更长仿真：

1. 目标到达率不低于基线。
2. 巡航速度不低于基线或有明确安全收益。
3. 不出现明显速度/加速度失控。
4. seed 3 静态点云净空不劣于基线。
5. 不依赖缺失碰撞数据宣称成功。

当前小样本结果使 E4 通过“进入下一轮仿真”的门，但未通过真机门。E5 不在本轮盲目追加；
优先补碰撞事件与扩大种子数。

## 复现命令

容器：

```bash
docker start yopo360
docker exec -it yopo360 bash
```

训练示例：

```bash
cd /workspace/YOPO/YOPO
/opt/venv/bin/python train_yopo.py \
  --pretrained=1 --trial=36 --epoch=20 \
  --output_trial=52 --config=x5_level_18m_a12.yaml
```

训练默认禁止覆盖已有输出；只有明确续训时使用 `YOPO_RESUME=1`。

单候选评估：

```bash
cd /workspace/YOPO
bash tools/eval_x5_candidate.sh \
  x5_level_18m_a12.yaml 52 5 10 11350 3
```

批量入口：

```bash
cd /workspace/YOPO
bash tools/run_yopo360_15ms_2day.sh eval E0 10 11350 3
bash tools/run_yopo360_15ms_2day.sh eval E2 10 11351 3
bash tools/run_yopo360_15ms_2day.sh eval E3 10 11352 3
bash tools/run_yopo360_15ms_2day.sh eval E4 10 11353 3
```

严格基线模型校验：

```bash
sha256sum YOPO/saved/YOPO_36/epoch20.pth
```

期望：

```text
023e5398f47b31450f044fb70f45e0b4459b8aa0cc77d41926ee463c203e2e72
```

## 后续验收顺序

1. 给 Simulator 增加明确的碰撞事件和接触时间统计。
2. E0/E4 至少各跑 10 个固定种子、单次 60 秒，并保存每个运行时地图。
3. 加入深度空洞、2–3 帧延迟、roll/pitch 瞬态和目标高度阶跃。
4. 完成 S1–S5 场景矩阵后，再决定是否进行低速系留真机。
5. 真机按低速、10 m/s、12 m/s、15 m/s 分级放行，任何阶段不满足急停/净空门即回退。
