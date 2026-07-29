# YOPO 当前策略清单

更新日期：2026-07-29。

## 1. 当前可运行策略

| 分类 | 权重与配置 | 状态 | 适用范围 |
|---|---|---|---|
| 当前发布/演示默认 | `YOPO_55/epoch10` + `x5_cruise15_18m_a12_mask_wc3.yaml` | `start_demo.sh` 与实机Planner默认；尚未获真机高速批准 | 16 m/s训练容量、18 m规划距离、Mask增强、`wc=3`；10-seed静态无碰撞率90% |
| 早期稳定仿真 E4 | `YOPO_52/epoch5` + `x5_level_18m_a12.yaml` | 仅本地保留，不随本次Release发布 | 18 m规划距离、12 m/s²规划加速度；早期3 seeds均到达，适合历史回归 |
| 原版/历史基线 | `YOPO_1/epoch50`、`YOPO_18/epoch50`、`YOPO_36/epoch5–20` + `traj_opt.yaml` | 仅用于复现和回归 | 原版单目、旧四相机及上游ERP基线 |

## 2. 训练父模型，不作为部署策略

| 权重与配置 | 用途 |
|---|---|
| `YOPO_53/epoch10` + `x5_cruise15_18m_a12_control.yaml` | 无Mask增强对照组 |
| `YOPO_54/epoch30` + `x5_cruise15_18m_a12_mask.yaml` | Mask增强训练父模型，也是`YOPO_55`的父模型 |

这些资产用于消融、回归和继续研究，不应被一键演示脚本自动选中。

## 3. 默认关闭的研究策略

| 权重与配置 | 参数 | 实测结论 |
|---|---|---|
| `YOPO_62/epoch5` + `x5_cruise15_18m_a12_mask_wc3_dual_f015_s60.yaml` | near `r=0.60`、far `r=1.20`、far weight `0.15`、60采样点 | 相对`YOPO_55/e10`把平均绕行起点从11.09 m提前到12.73 m，障碍场景无碰撞到达率从70%提高到75%，但未达到95%门槛 |

双尺度代码保留，基础配置中的`safety_far_weight`仍为`0.0`，所以不会被普通策略
意外启用。`YOPO_62/e5`仅用于后续改进数据和远场损失后的研究对照，不替换当前默认。

## 4. 当前推荐

- 本次私有Release和一键Demo统一使用
  `YOPO_55/epoch10 + x5_cruise15_18m_a12_mask_wc3.yaml`，避免新克隆环境默认查找
  未发布的YOPO_52权重。
- `YOPO_52/epoch5 + x5_level_18m_a12.yaml`仍是早期稳定仿真对照，但不再是发布默认。
- 目前综合证据最充分的安全参数仍为
  `d0=1.20、r=0.60、wc=3.0、18 m规划距离、12 m/s²规划加速度`。
- `YOPO_62/e5`是相对指标最好的远场研究候选，但不是已经通过发布验收的“最好部署
  策略”。实机高速飞行仍未批准。

## 5. 已清理策略

以下分支已有闭环证据判退，其checkpoint、专用配置和可误启动的训练入口已清理：

- 单尺度扩大`r`：`YOPO_59`（`r=0.75`）、`YOPO_60`（`r=0.80`）；
- 双尺度非最优权重：`YOPO_61`（far weight 0.10）、`YOPO_63`（0.20）；
- 双尺度退化节点：`YOPO_62/epoch10`、`YOPO_62/epoch15`；
- SafetyLoss 60点单变量分支：`YOPO_64/e5/e10`，sparse成功率由9/10降至
  8/10且jerk显著增加，未触发a14/a16训练；
- Planning acceleration a14单变量分支：`YOPO_65/e5/e10`；e10与基线同为9/10，
  但新增seed8碰撞且最坏净空退化0.40 m，因此不晋级a16；
- 密集近目标连续性分支：`YOPO_68/e5`未提高8/10成功率且新增一次情况B，
  `YOPO_68/e10`筛选退化为2/5；权重、配置、元数据和专用工具均已清理，只保留
  `docs/near_goal_continuity_experiment.md`；
- 更早判退分支：`wc=4`、低学习率续训、20 m/s²规划加速度分支；
- 无有效checkpoint的`YOPO_58`残留目录。

完整失败原因、指标和checkpoint摘要仍保存在
`docs/far_obstacle_safety_experiment.md`、`docs/cruise15_mask_training.md`及
`docs/near_goal_continuity_experiment.md`、`results/`中，清理不会抹除实验结论。
