# YOPO-360 X5 Cruise-15 完整改动清单

## 1. 对比基线和分级标准

本文只以以下版本作为差异基线：

- 仓库：<https://github.com/zwhhhhh9/YOPO_360>
- 分支：`velocity_15ms`
- 提交：`d817c7aace120350780a26df11f7ea6af5ad4850`
- 提交说明：`Add latest trained policy YOPO_36 (wg=0.13, wc=2.0, d0=1.2, 15 m/s)`

分级含义：

- **核心**：改变传感器输入、网络训练、规划/控制运行契约或安全结论，直接影响策略语义。
- **重点**：不改变网络基本结构，但显著影响可操作性、可观测性、复现能力或验收质量。
- **配套**：为核心和重点功能提供配置、脚本、文档、清理或结果证据；每项仍需明确说明。

## 2. 核心修改

### 核心 1：X5重力水平ERP深度链路

**目的**

X5在高速飞行时存在明显roll/pitch。如果直接把机体姿态深度输入网络，地平线和障碍物
方向会随姿态转动，训练数据与运行时几何语义不一致。

**实现**

- Simulator深度相机可使用只保留yaw的重力水平姿态，LiDAR仍保留完整机体姿态。
- 数据生成器默认生成水平深度，同时保留`--body-attitude-depth`用于复现旧数据。
- Planner默认`--leveled_depth=1`，把里程计状态变换到与水平深度一致的参考系。
- `leveled_depth`、相机模型、图像尺寸和ERP水平环绕关系进入配置校验。

**效果**

训练、仿真和Planner使用相同的水平深度语义；高速倾斜时不再把相机姿态变化误当成环境
结构变化。该修改不改变LiDAR测量姿态，也不把规划器升级为完全自由3D规划器。

**代码与证据**

- `Simulator/src/src/sensor_simulator.cpp`
- `Simulator/src/src/test_simulator_cuda.cpp`
- `Simulator/src/src/dataset_generator.cpp`
- `YOPO/test_yopo_ros.py`
- `docs/yopo360_15ms_2day_report.md`

### 核心 2：Depth+Mask双通道输入契约

**目的**

ERP拼接、实机深度空洞和无效像素不能作为正常距离输入网络，否则网络可能利用无效区的
残留深度产生错误轨迹。

**实现**

- 输入改为`[depth, valid_mask]`两通道。
- 有效像素统一定义为：

  ```text
  (mask > 127) AND isfinite(depth) AND depth >= depth_min_m
  ```

- 无效区使用其余有效深度均值填充；整帧无效时填归一化远值。
- Mask使用最近邻缩放，避免插值制造中间有效值。
- 推理端、训练端和离线故障评测复用`YOPO/policy/depth_mask.py`中的相同逻辑。

**效果**

无效像素不会泄漏原始深度；训练、验证和在线推理采用相同阈值和填充方式。缺少Mask的
旧单通道数据仍可按全有效兼容加载。

**代码与证据**

- `YOPO/policy/depth_mask.py`
- `YOPO/policy/yopo_dataset.py`
- `YOPO/test_yopo_ros.py`
- `YOPO/tests/test_depth_mask.py`
- `results/cruise15/mask_augmentation_stats.json`

### 核心 3：Cruise-15速度、范围和加速度训练配置

**目的**

原`velocity_15ms`基线的10 m规划范围和8 m/s²加速度对15 m/s巡航前瞻不足，需要在
不盲目外推旧6 m/s模型的前提下比较更长范围和不同加速度尺度。

**实现**

- 增加10/12/14/16/18 m规划距离与8/10/12/15 m/s²加速度配置。
- Cruise-15发布配置采用16 m/s训练容量、15 m/s任务巡航、18 m规划距离和12 m/s²
  规划加速度。
- 高速速度混合分布为14–16 m/s占85%、10–14占10%、0–10占5%。
- 增加可选的结构化加速度模长混合，并对区间连续性、概率和上限做配置校验。

**效果**

所有候选都从合法的YOPO_36/epoch20基线继续训练，没有把6 m/s权重直接缩放到15 m/s。
首轮E4（YOPO_52/e5）证明18 m/a12比18 m/a15稳定；后续发布策略YOPO_55沿用
18 m/a12。

**代码与证据**

- `YOPO/config/config.py`
- `YOPO/config/x5_level_*.yaml`
- `YOPO/config/x5_cruise15_*.yaml`
- `YOPO/policy/yopo_dataset.py`
- `YOPO/tests/test_acceleration_mixture.py`
- `docs/yopo360_15ms_2day_report.md`

### 核心 4：结构化Mask增强和确定性故障验证

**目的**

全白仿真Mask不能代表实机ERP空洞，仅在训练中随机丢单像素也不能模拟成片失效。

**实现**

- 训练时按概率生成跨ERP水平接缝的矩形、椭圆和条带空洞。
- 对空洞比例、数量、宽高、条带概率和最低有效率设置可校验配置。
- 验证集默认不做随机增强；另提供固定10/20/30%空洞的确定性压力测试。
- 增加10,000次固定种子统计工具，验证空洞分布和最低有效率。

**效果**

训练样本能够覆盖结构化深度缺失，同时正常验证保持可重复。YOPO_54在确定性Mask集上
显著优于无增强对照，但继续训练到e30后增益不足，因此通过机器可读门控停止。

**代码与证据**

- `YOPO/policy/depth_mask.py`
- `YOPO/policy/yopo_dataset.py`
- `YOPO/eval_yopo_checkpoint.py`
- `tools/check_mask_augmentation.py`
- `docs/cruise15_mask_training.md`

### 核心 5：可恢复、可追溯的训练Checkpoint

**目的**

旧训练只保存`state_dict`，续训无法恢复优化器和随机状态，也不能证明数据集与配置没有
变化。

**实现**

- 新格式保存模型、AdamW、已完成epoch、Python/NumPy/PyTorch RNG、配置快照、
  父checkpoint SHA256和数据集指纹。
- 续训检查epoch、配置快照和数据集指纹；不匹配时拒绝继续。
- 保存使用临时文件再原子替换，默认禁止覆盖已有checkpoint。
- 保留旧`state_dict`权重的兼容加载；显式微调可选择重置优化器。

**效果**

10-epoch分段训练可以真正恢复而不是“重新加载权重后重新开始”；候选来源和数据变化
可审计，失败实验也能回溯到准确父节点。

**代码与证据**

- `YOPO/policy/yopo_trainer.py`
- `YOPO/train_yopo.py`
- `YOPO/tests/test_checkpoint_resume.py`
- `results/cruise15/checkpoint_cleanup_manifest.json`

### 核心 6：逐深度帧重规划与运行频率契约

**目的**

深度频率、重规划频率和控制频率原先容易混淆，独立限频还会产生旧帧排队。

**实现**

- 支持15/33/50 Hz深度输入档位，每个可处理深度帧触发一次推理和重规划。
- 忙时丢弃当前帧而不排队，统计输入率、重规划率、丢帧率、深度间隔和深度年龄。
- Simulator用ROS Timer独立发布深度，不再依赖100 Hz里程计整除。
- 仿真默认期望33 Hz；实机Planner默认期望15 Hz。频率偏差只告警，不篡改相机流。
- 删除独立`replan_fps`参数，避免“输入一档、重规划另一档”的双重含义。

**效果**

实测深度与重规划频率可以一一核对；33和50 Hz历史实验可复现，15 Hz成为实机接口的
明确验收档位，但不代表真机高速已批准。

**代码与证据**

- `Simulator/src/src/test_simulator_cuda.cpp`
- `YOPO/test_yopo_ros.py`
- `YOPO/tests/test_runtime_rates.py`
- `results/cruise15/frequency_safety_summary.json`

### 核心 7：200 Hz控制、加速度硬限幅和总倾角限制

**目的**

Planner轨迹命令、SO3控制循环和安全限幅需要共享明确频率；非有限加速度或倾角求解退化
时不能继续发送不可控指令。

**实现**

- Planner轨迹插值和NetworkControl默认都使用200 Hz，可通过`control_rate_hz`配置。
- Controller对加速度向量执行25 m/s²硬限幅，非有限输入退回悬停。
- 总倾角上限默认60°并限制在`(0, 60]`；退化或无效解退回悬停。
- 运行时在ROS日志和Flight Status中显示控制频率、加速度硬上限和实际/允许总倾角。

**效果**

控制频率不再隐含为50 Hz；极端输入有确定的失败安全行为。限幅是软件保护，不等于
YOPO_55已经满足所有真实飞行器动力学约束。

**代码与证据**

- `Controller/src/so3_control/include/so3_control/NetworkControl.h`
- `Controller/src/so3_control/src/NetworkControl.cpp`
- `Controller/src/so3_control/launch/controller_network.launch`
- `YOPO/test_yopo_ros.py`
- `docs/tilt_and_acceleration_optimization.md`

### 核心 8：安全损失、净空语义和远场研究

**目的**

单纯增大指数安全损失的`r`会扩大远场尾部，同时削弱近场惩罚，需要在保留近场项的条件
下验证远场提前绕行。

**实现**

- 安全配置显式拆分`vehicle_radius_m=0.60`与`safety_margin_m=0.60`，
  `d0=1.20`保持不变。
- 可选双尺度代价在原`r=0.60`近场项上叠加`far_weight × exp(...)`远场项。
- 普通YOPO_55配置固定`far_weight=0.0`，研究项不会被意外启用。
- 评测同时记录中心到障碍物表面距离与机体表面净空：

  ```text
  minimum_surface_clearance =
      minimum_center_to_obstacle - vehicle_radius
  ```

**效果**

YOPO_62/e5把平均绕行起点提前1.64 m，但30-run障碍场景无碰撞到达率只有75%，并且
最大瞬时加速度、净空和Mask故障指标未过门槛，因此只保留为默认关闭的研究对照，不替换
YOPO_55发布策略。

**代码与证据**

- `YOPO/loss/safety_loss.py`
- `YOPO/config/x5_cruise15_18m_a12_mask_wc3_dual_f015_s60.yaml`
- `YOPO/tests/test_safety_loss_profile.py`
- `docs/far_obstacle_safety_experiment.md`
- `results/far_safety/formal_YOPO62_e5_vs_YOPO55_e10.json`

## 3. 重点修改

### 重点 1：RViz Goal3D工具

- **目的**：允许操作员在RViz中直接指定x/y/z目标，而不只使用2D Nav Goal。
- **实现**：新增`Goal3DTool`，向`/yopo/goal_3d`发布`PoseStamped`，支持目标高度和
  文本大小设置。
- **效果**：可交互修改固定高度规划平面。Planner仍把候选末端z投影到
  `fixed_height`，所以不是完全自由3D规划。

### 重点 2：Flight Status固定面板

- **目的**：把速度、姿态、规划尺度、安全上限和实时性能集中显示，避免只看终端日志。
- **实现**：新增RViz Panel订阅`/yopo_net/flight_status`诊断数组，分Flight、Planner、
  Performance三组显示，并检测消息过期。
- **效果**：可实时看到速度、总倾角、目标高度、候选编号、有效深度、深度/重规划率、
  丢帧率、推理和总延迟；显示本身不改变规划结果。

### 重点 3：历史飞行航迹

- **目的**：RViz原来只能看到当前预测轨迹，无法观察整个会话的实际飞行路径。
- **实现**：Planner以10 Hz采样、5 Hz发布`/yopo_net/flight_path`，最多保留6000点；
  RViz增加绿色Path显示。
- **效果**：新Goal不会清除当前会话历史轨迹，便于判断绕行、振荡和实际执行路线。

### 重点 4：可复现闭环监控和安全门控

- **目的**：统一Goal之后的计时、速度、净空、碰撞、加速度、jerk、延迟与频率口径。
- **实现**：`monitor_x5_eval.py`订阅里程计、LiDAR、控制命令和诊断数据，修正LiDAR
  坐标并过滤地面；矩阵脚本固定场景、seed、持续时间和端口；汇总器按门槛返回非零状态。
- **效果**：未知碰撞不会被算作成功；失败候选通过promotion JSON被自动阻止继续训练。
  当前碰撞仍由LiDAR机体表面净空`<=0`推断，不是物理接触topic。

### 重点 5：Docker一键演示和独立实机Planner入口

- **目的**：减少手动启动roscore、Controller、Simulator、Planner和RViz时的顺序错误。
- **实现**：宿主机脚本创建/复用`yopo360`容器，在tmux中启动各节点，支持检查、停止、
  dry-run和参数校验；实机入口只启动Planner/RViz，不停止或修改相机、VINS和飞控。
- **效果**：新克隆环境默认使用本次发布的YOPO_55/e10；33 Hz是仿真默认，15 Hz是实机
  期望输入，控制频率默认200 Hz。

## 4. 配套修改

| 修改 | 目的与效果 |
|---|---|
| Simulator场景默认改为森林并启用天花板 | 让默认演示包含更接近全景避障的三维环境边界；不表示所有场景都已通过。 |
| LiDAR FOV近似Mid-360S | 把规则16线仿真FOV改为`-7°–52°`、21 m；只近似视场，不模拟Livox非重复扫描。 |
| 移除LiDAR命中点体素中心回写 | 避免点云平面被量化成阶梯曲面，提高净空计算的几何连续性。 |
| 深度归一化一致性检查 | 启动训练/仿真评测前比较Simulator量程与YOPO `depth_max_m`，不一致直接失败。 |
| 稠密Goal选择工具 | 固定seed生成可达/故意阻塞目标，用于近目标连续性研究，避免人工挑选。 |
| Checkpoint清理工具 | 先生成含SHA256和淘汰原因的清单，再只删除清单内失败权重，防止误删有效模型。 |
| `.gitignore`细化 | 数据集、构建产物、失败权重和逐run ROS日志留在本地；Git只保存结构化结果与关键训练证据。 |
| 中文实验文档 | 记录首轮两天实验、Mask训练、频率、远场安全、近目标失败实验、倾角/加速度消融和下一阶段计划。 |
| 单元测试 | 覆盖Mask、加速度混合、checkpoint恢复、运行频率、航迹边界和安全损失兼容性。 |

## 5. 当前发布策略及未发布资产

本次唯一发布的训练权重：

```text
YOPO_55/epoch10
SHA256 4b5f85f22ef26d0230f6b15000eb010bbb0b8f6c46d4bd573491e81a6b7711b6
配置   YOPO/config/x5_cruise15_18m_a12_mask_wc3.yaml
```

以下资产继续保留在本机，不进入本次GitHub Release：

- YOPO_52/e5：早期稳定仿真E4；
- YOPO_62/e5：相对最好的远场研究候选，但未通过发布门槛；
- YOPO_53/54：训练对照和父节点；
- YOPO_64/65等失败消融权重；
- `dataset_x5_level`、构建目录、缓存和每次ROS运行原始日志。

它们的必要结论、配置和SHA仍由`docs/`与`results/`中的结构化证据保留。

## 6. 不能误述的限制

1. 当前Planner没有`APPROACH / GOAL_STOPPING / GOAL_HOLD /
   NEAR_GOAL_SAFE_STOP`状态机；进入到达半径不等于停稳。
2. Goal3D只改变固定高度平面，不是完整自由3D规划。
3. 仿真碰撞由LiDAR净空推断，不是接触动力学事件。
4. YOPO_55在静态10-seed实验中无碰撞率90%，低于95%发布门槛。
5. 18 m规划范围相对20 m深度截断只留2 m几何余量。
6. 15 Hz实机输入、VINS延迟、X5真实空洞、动力学和急停链路尚未完成完整验收。
7. 因此本版本是“可复现的仿真和实机接口研究基线”，不是“15 m/s真机安全发布版”。

## 7. 文档索引

| 文档 | 类型 | 内容 |
|---|---|---|
| `README.md` | 当前入口 | 安装、下载、演示、训练、调参、接口和限制 |
| `docs/MODEL_YOPO55_zh-CN.md` | 当前模型卡 | 权重身份、配置、结果、校验和边界 |
| `scripts/README.md` | 当前操作指南 | Docker演示、实机Planner、训练和评测命令 |
| `docs/current_strategy_inventory.md` | 当前资产清单 | 可运行、研究、父节点和已清理策略 |
| `docs/cruise15_mask_training.md` | 实验记录 | Mask、续训、`wc`、频率和A20结论 |
| `docs/far_obstacle_safety_experiment.md` | 实验记录 | 单/双尺度远场安全损失及30-run结果 |
| `docs/near_goal_continuity_experiment.md` | 失败实验 | 近目标课程训练的淘汰原因 |
| `docs/tilt_and_acceleration_optimization.md` | 实验记录 | 总倾角、S60和a14消融 |
| `docs/yopo360_15ms_2day_*.md` | 历史阶段 | 首轮计划、审计和报告 |
| `docs/next_avoidance_speed_plan.md` | 后续计划 | 尚未实施的避障与速度验证路线 |
