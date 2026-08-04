# Repository Guidelines

## 项目结构与模块组织

- `YOPO/`：PyTorch 网络、损失函数、训练/推理入口及 YAML 配置；单元测试位于 `YOPO/tests/`。
- `Simulator/src/`：ROS 1/CUDA 传感器与随机地图仿真包，源码、头文件和配置分别放在 `src/`、`include/`、`config/`。
- `Controller/src/`：SO3 控制器、四旋翼动力学、消息包和 RViz 插件。
- `scripts/`：Docker、演示、训练、实机 Planner 和评测的推荐入口；`tools/` 存放结果检查与汇总工具。
- `docs/` 与 `results/`：设计/实验文档及可复核的 JSON/CSV 结果。不要提交本地数据集、构建目录、原始 ROS 日志或临时 checkpoint。

## 构建、测试与开发命令

所有命令从仓库根目录执行：

```bash
bash scripts/start_demo.sh --dry-run  # 校验模型、配置和启动参数
bash scripts/start_demo.sh            # 增量构建并启动默认 Docker/ROS 仿真
bash scripts/demo_status.sh           # 检查容器、tmux 与 ROS 节点状态
bash scripts/stop_demo.sh             # 停止演示
cd YOPO && python3 -m unittest discover -s tests -p 'test_*.py'
```

手动构建时，分别进入 `Controller/` 和 `Simulator/` 运行 `catkin_make -j2`。Python 依赖记录在 `YOPO/requirements.txt`，需匹配项目指定的 CUDA/PyTorch 版本。

## 编码风格与命名约定

Python 使用 4 空格缩进，模块、函数和变量采用 `snake_case`，类采用 `PascalCase`；新增公共逻辑应保持类型、张量形状和单位含义清晰。C++/CUDA 延续相邻文件的 ROS 风格与现有大括号布局，类型用 `PascalCase`，文件名和 ROS topic 使用小写下划线。Shell 脚本应使用 `#!/usr/bin/env bash` 与 `set -euo pipefail`。仓库未配置统一格式化器，提交前请保持改动最小并遵循所在文件风格。

## 测试指南

测试基于 Python `unittest`，文件命名为 `test_<feature>.py`，方法命名为 `test_<behavior>`。涉及 Mask、checkpoint、运行频率、损失或加速度契约时，应补充确定性边界测试。ROS/CUDA 改动除单元测试外，至少执行 dry-run；运行时改动应完成默认仿真并记录配置、seed 和关键结果。

## 提交与 Pull Request

近期提交采用“类别：简明动作”格式，例如 `核心：完善 Mask 训练与断点恢复`、`文档发布：补充模型下载入口`。每次提交聚焦一个主题，避免混入生成物。PR 应说明目的、影响目录、验证命令和结果，关联 Issue；涉及 RViz/可视化时附截图，涉及策略或安全指标时附配置、checkpoint、seed 及结果路径。

## 安全与配置

禁止提交密钥、机器专属路径或大型数据资产。配置变更优先新增/修改 `YOPO/config/*.yaml`，不要把实验参数硬编码到脚本。当前策略仅为仿真和接口研究基线；未经分级验收，不得将其描述为已批准的 15 m/s 真机方案。
