# YOPO_55 / epoch10 模型卡

## 1. 资产身份

| 项目 | 内容 |
|---|---|
| Checkpoint | `YOPO/saved/YOPO_55/epoch10.pth` |
| SHA256 | `4b5f85f22ef26d0230f6b15000eb010bbb0b8f6c46d4bd573491e81a6b7711b6` |
| 配套配置 | `YOPO/config/x5_cruise15_18m_a12_mask_wc3.yaml` |
| 发布标签 | `x5-yopo55-e10-20260729` |
| 用途 | X5水平深度、Cruise-15仿真演示和后续研究基线 |
| 发布状态 | 仿真/接口基线；**未批准15 m/s真机高速飞行** |

Checkpoint与配置必须成对使用。仅替换权重而继续沿用其他trial的输入通道、深度范围、
速度、加速度或规划距离配置，虽然可能成功加载，但输出尺度不再可信。

## 2. 输入与规划契约

- 输入：`[depth, valid_mask]` 两通道，分辨率`192×384`。
- 深度：ERP全景深度，重力水平；有效范围`0.04–20.0 m`。
- Mask：`mono8`，满足`mask > 127`且深度有限、深度不小于`0.04 m`才有效。
- 训练速度容量：`16 m/s`；任务巡航目标：`15 m/s`。
- 规划末端最大距离：`18 m`；规划/训练加速度尺度：`12 m/s²`。
- 安全参数：`wc=3.0`、`d0=1.20 m`、`r=0.60 m`。
- `d0`在本项目中解释为`0.60 m`机体半径加`0.60 m`期望余量。
- 普通发布配置中`SafetyLoss`远场附加项关闭：`safety_far_weight=0.0`。

## 3. 训练来源

YOPO_55从Mask训练父模型`YOPO_54/epoch30`分叉，只把静态安全权重从`wc=2`提高到
`wc=3`，重置优化器并微调10 epoch。父模型由
`zwhhhhh9/YOPO_360:velocity_15ms`的YOPO_36基线继续训练而来，使用25,000组X5重力
水平深度/Mask数据和结构化ERP空洞增强。

训练代码保存模型、AdamW状态、epoch、随机数状态、配置快照、父权重SHA256和数据集
指纹；续训时会验证配置与数据来源，避免只恢复网络权重造成不可重复的“伪续训”。

## 4. 已知结果

在静态稀疏柱体、相同10个seed、每次60秒的闭环对照中：

| 模型 | `wc` | 无碰撞率 | 稳态均速 |
|---|---:|---:|---:|
| YOPO_54/e30 | 2 | 60% | 15.134 m/s |
| **YOPO_55/e10** | **3** | **90%** | **15.069 m/s** |
| YOPO_56/e10 | 4 | 66.7% | 14.906 m/s |

YOPO_55相对父模型提高30个百分点，速度下降约0.43%，是本轮单变量静态安全实验中
最好的可发布基线。但是90%仍低于预设95%门槛，且后续`YOPO_55/e20`退化，因此没有
继续把“更多epoch”当作默认改进方向。

完整证据见：

- `docs/cruise15_mask_training.md`
- `docs/current_strategy_inventory.md`
- `results/cruise15/static_safety_wc_summary.json`
- `results/cruise15/promotion_static_wc3_epoch10.json`

## 5. 下载、安装与校验

从本版公开Release下载后，将权重放到：

```text
YOPO/saved/YOPO_55/epoch10.pth
```

校验：

```bash
sha256sum YOPO/saved/YOPO_55/epoch10.pth
```

必须得到：

```text
4b5f85f22ef26d0230f6b15000eb010bbb0b8f6c46d4bd573491e81a6b7711b6
```

仿真启动：

```bash
bash scripts/start_demo.sh
```

或显式调用：

```bash
bash scripts/start_demo.sh \
  --trial 55 --epoch 10 \
  --config x5_cruise15_18m_a12_mask_wc3.yaml \
  --depth-fps 33 --control-rate-hz 200 --max-tilt-deg 60
```

## 6. 安全边界

- 当前Planner在目标距离严格小于`arrival_distance_m`时标记到达，没有停稳状态机。
- Goal3D的z值只修改固定高度平面，不代表完整自由3D规划。
- 仿真“碰撞”由LiDAR点云换算机体表面净空后推断，不是物理接触传感器事件。
- 33/50 Hz历史结果不能替代X5实机15 Hz链路的完整验收。
- 未完成系留低速、10/12/15 m/s逐级实机放行，因此不得直接用于15 m/s真机飞行。
