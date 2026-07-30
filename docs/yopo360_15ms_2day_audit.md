# YOPO-360 X5 / 15 m/s 两天代码审计

## 1. 审计边界与结论

- 上游：`zwhhhhh9/YOPO_360`
- 基线分支与提交：`velocity_15ms@d817c7aace120350780a26df11f7ea6af5ad4850`
- 实验分支：`feat/x5-level-rviz3d-15ms`
- 功能提交：
  - `f908a079c508920b06ca42c26370d605b4a5f66a`：X5 水平深度、RViz 3D Goal、状态显示、独立训练/评估入口。
  - `ad31f7876134673752afd236eb5b7adbb73d6207`：18 m 规划范围下的加速度消融。
- 参考实现：`~/ros1/YOPO_DA_nova_main@3fa6ec1` 的 RViz Goal3D 与状态显示，以及
  `~/ros1/YOPO_DA_nova@4664331` 的水平相机数据生成行为。迁移以当前仓库的数据契约为准，
  没有复制参考工程的 Docker、硬地面钳制、前视相机网格或构建产物。

确认结论：

1. 已有明确、可开关的地面/地平线水平校准。仿真深度渲染和推理规划坐标系只保留
   yaw；LiDAR 与机体真实姿态仍使用完整四元数。
2. RViz 修改仅包括自由选择三维目标和关键状态显示，不引入地板/天花板约束。
3. 原高度代价约束未改：`fixed_height=0.8`、`wh=20.0`、`HeightLoss` 均保留。
   RViz 目标的 z 只更新原有固定高度平面，并不把当前规划器变成真正的自由 3D 轨迹规划器。
4. 当前最好的仿真候选是 E4：18 m 范围、训练加速度 12 m/s²、速度混合采样，
   3 个种子均到达 2 m 阈值；但没有碰撞事件，因此不能宣称无碰撞成功率或真机可用。

## 2. 从深度到控制的链路

### 2.1 深度数据契约

| 环节 | 契约 | 代码位置 |
|---|---|---|
| 仿真发布 | `/depth_image`、`/depth_mask`，最大深度 20 m | `Simulator/src/config/config.yaml:3-4,86` |
| 在线输入 | `32FC1` 按米；`16UC1` 按毫米并除以 1000 | `YOPO/test_yopo_ros.py:245-252` |
| 尺寸/通道 | `[B,2,192,384]`；深度 + 有效掩码 | `YOPO/config/traj_opt.yaml:20-23` |
| 在线归一化 | `min(depth,20)/20`；无效值由全景有效像素均值填充 | `YOPO/test_yopo_ros.py:254-284` |
| 离线数据 | PNG 深度除以 65535；同步读取有效掩码 | `YOPO/policy/yopo_dataset.py:102-119` |
| ERP 卷积边界 | 水平循环 padding，垂直零 padding | `YOPO/policy/backbone.py:9-40` |

水平校准入口：

- `Simulator/src/src/test_simulator_cuda.cpp:31,390-403`：`~use_leveled_depth=true`
  时，深度相机姿态只采用当前 yaw；LiDAR 继续使用完整姿态。
- `Simulator/src/src/dataset_generator.cpp:85-100,164-168,277`：
  `--leveled-depth` 生成 roll/pitch 为零的相机位姿和对应深度。
- `YOPO/test_yopo_ros.py:216-229`：在线规划使用与水平深度一致的 yaw-only
  `Rotation_wc/Rotation_cw`，避免图像坐标系和状态坐标系错配。

这里的“水平”是重力对齐的深度/规划参考系，不是修改地图中的地面，也不是为障碍物增加
地板或天花板代价。

有效掩码使用可配置的 `depth_mask_threshold`。默认值 127 是 MONO8 的中点：
`0..127` 判为无效，`128..255` 判为有效；仿真器目前明确输出 255。阈值记录在每个
`x5_level_*.yaml` 中，并同时用于离线训练数据和在线推理。RViz 显示实际规则
`mask > 127; uint8 0..255`。

Simulator 的 `camera.max_depth_dist` 与 YOPO 的 `depth_max_m` 有意保留为两个入口：
前者属于仿真传感器，后者属于可独立部署到真机的规划器输入契约，YOPO 不依赖
Simulator 包。仿真训练/评估前必须校验两者一致；真机则只需让相机驱动输出单位和
YOPO 的 `depth_max_m` 匹配。

### 2.2 网络输入输出与候选轨迹

- 状态输入为 9 维：相机坐标系中的速度、加速度、目标方向。
- 每格输出 10 维：9 维末端状态和 1 个分数。末端状态经 `tanh`，分数经
  `softplus`，见 `YOPO/policy/yopo_network.py:18-20,38-39`。
- ERP 特征格为 `12 × 6`，径向层数为 1，共 72 条候选，见
  `YOPO/config/traj_opt.yaml:26-27,42-43`。
- 末端位置最大半径为 `2R`，见 `YOPO/policy/state_transform.py:35`；状态按训练
  速度和加速度归一化，见 `YOPO/policy/state_transform.py:116-122`。
- 选中最低分候选后，以五次多项式连接当前状态与预测末端状态，再交给控制器。

原有高度行为仍在 `YOPO/test_yopo_ros.py:329`：选中候选的 z 末端位置被投影到
`fixed_height` 平面。Goal3D 的 z 只是改变这个平面的目标值。因此本分支实现的是
“RViz 可指定 3D 目标高度 + 固定高度平面规划”，不能描述为完全自由 3D 规划。

## 3. 速度、范围、时间和加速度缩放

记 `R=radio_range`，则：

```text
最大末端距离 D = 2R
T_train = 2R / v_train
ratio = 1                         (training)
ratio = v_test / v_train          (testing)
v_max(test) = ratio * v_train
a_max(test) = ratio² * a_train
T(test) = T_train / ratio = 2R / v_test
```

实现位置为 `YOPO/config/config.py:28-29`、
`YOPO/policy/primitive.py:10-13` 和
`YOPO/policy/state_transform.py:35,44-45`。

基线 `v_test=v_train=15 m/s`，所以 `ratio=1`、范围 10 m、`T=0.667 s`、
`a_max=8 m/s²`。如果错误地拿早期 `v_train=6` 的模型直接以 15 m/s 测试，
则 ratio 为 2.5、加速度会放大 6.25 倍、轨迹时间缩短到 0.4 倍；本分支没有这样做。

本次候选把范围依次扩到 12、14、16、18 m。相对于 20 m 深度上限，16 m 只剩
4 m 观测余量，18 m 只剩 2 m，因此 18 m 不应继续外推而不补充更严格的安全评估。

## 4. 训练分布与损失

基线状态采样使用水平各向同性高斯和全角 yaw，见
`YOPO/config/traj_opt.yaml:49-67`。高速候选增加总速度混合分布：

- 12–16 m/s：60%
- 8–12 m/s：25%
- 0–8 m/s：15%
- 水平方向均匀，垂直速度占总速度不超过 0.3

实现位于 `YOPO/policy/yopo_dataset.py:29-39,143-164`。100,000 次抽样实测比例为
60.169% / 24.766% / 15.065%，速度小于 16 m/s，垂直占比不超过 0.3。

损失权重保持：

```text
wg=0.13, ws=10, wa=1, wc=2, wh=20
d0=1.2 m, 机体半径 r=0.6 m
```

损失组合见 `YOPO/policy/loss_function.py:88-93`。安全代价在训练时查询 ESDF，并对
小于 `d0` 的净距离施加指数代价，见 `YOPO/policy/loss_function.py:18-19,106`。
高度损失实现在 `YOPO/policy/loss_function.py:12,32`，本次没有修改。推理端没有
独立的硬碰撞检查器或紧急制动逻辑，这是当前安全论证的主要缺口。

## 5. 已有模型与本次模型

仓库里虽然存在 YOPO_1、YOPO_18、YOPO_36 等资产，本分支唯一合法基线是：

```text
YOPO/saved/YOPO_36/epoch20.pth
SHA256 023e5398f47b31450f044fb70f45e0b4459b8aa0cc77d41926ee463c203e2e72
```

本次所有候选均从该模型初始化，没有用 YOPO_17/18/19/1 代替成功基线。候选训练使用
25,000 组水平深度/掩码，5 张地图；模型与数据保存在本机但按规定不提交到 Git。

## 6. RViz 与可观测性

- `Controller/src/utils/rviz_plugins/` 新增 `Goal3DTool`，发布
  `geometry_msgs/PoseStamped` 到 `/yopo/goal_3d`；支持工具栏快捷键、目标高度和字体大小。
- `YOPO/test_yopo_ros.py:104-213` 发布 `/yopo_net/flight_status` 诊断消息，显示速度、
  加速度、姿态、当前/目标高度、水平校准开关、规划范围、轨迹时间、候选编号、
  深度有效率和网络延迟。
- `YOPO/yopo.rviz` 加载 Goal3D 工具和固定 Flight Status 面板。

固定状态面板使用没有歧义的名称：

- `Planning horizon` 是最大轨迹末端距离 `2 × radio_range`，不是相机量程。
- `Depth max (clip)` 是规划器深度输入的最大截断距离，X5 配置为 20 m。
- `Selected candidate` 使用零起始的网络输出编号，如 `net[57] / 72`；72 是网络产生的
  候选总数，不表示 72 条轨迹都安全或可行。
- `Backend` 明确显示 `PyTorch` 或 `TensorRT`。
- `Valid depth` 同时显示实际阈值规则，如 `100.0% (mask > 127)`。

这些修改只改善操作与显示，不改变地面、天花板或高度代价。

## 7. 安全审计结论

E4 是两天窗口内最值得继续的候选，但暂不批准真机高速飞行，原因如下：

1. 只有 3 个仿真种子、每次 10 秒，统计量不足。
2. 当前仿真器没有碰撞事件 topic；CSV 中 `collision=UNKNOWN`，到达目标不能等价为无碰撞成功。
3. 仅 seed 3 计算了静态点云表面净空，seed 4/5 没保存运行时地图，不能补造数据。
4. 动态柱体只说明场景中有动态障碍，不代表网络学习了运动预测。
5. E4 实际巡航均值约 12.55 m/s，并非持续 15 m/s。
6. 18 m 范围距 20 m 深度截断只剩 2 m 余量，真机还需验证深度空洞、延迟、姿态瞬态和急停。

因此当前结论是“完成仿真候选筛选”，不是“完成 15 m/s 真机验收”。
