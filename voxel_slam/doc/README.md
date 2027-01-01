# voxel_slam 文档

本目录面向研究者、开发者和调参人员，说明本仓库中的 Voxel-SLAM 实现。理论依据是原论文 [`2410.08935v1.pdf`](2410.08935v1.pdf)（Liu et al., *Voxel-SLAM: A Complete, Accurate, and Versatile LiDAR-Inertial SLAM System*）。实现细节以当前源码为准；论文与源码不一致时，文档会单独标出。

## 阅读路径

| 读者 | 建议顺序 |
| --- | --- |
| 第一次接触系统 | [overview.md](overview.md) → [usage.md](usage.md) → [pipeline.md](pipeline.md) |
| 研究者 / 算法学习 | [overview.md](overview.md) → [algorithm.md](algorithm.md) → [pipeline.md](pipeline.md) → [paper_vs_code.md](paper_vs_code.md) |
| 开发者 | [architecture.md](architecture.md) → [developer.md](developer.md) → [parameters.md](parameters.md) |
| 调参与排障 | [usage.md](usage.md) → [parameters.md](parameters.md) → [troubleshooting.md](troubleshooting.md) |

## 文档列表

| 文件 | 内容 |
| --- | --- |
| [overview.md](overview.md) | 系统目标、五模块、四种数据关联、本仓库范围 |
| [architecture.md](architecture.md) | 进程结构、三线程、数据金字塔、坐标系、ROS 接口 |
| [algorithm.md](algorithm.md) | 状态定义、自适应体素地图、LIO、LiDAR-inertial BA、退化判定 |
| [pipeline.md](pipeline.md) | 初始化、里程计、局部建图、边缘化、复位的逐步流程 |
| [loop_global.md](loop_global.md) | 关键帧、STD 回环、PGO、地图重建、分层 GBA |
| [parameters.md](parameters.md) | YAML 参数、默认值、物理含义与调参策略 |
| [usage.md](usage.md) | 编译、启动、输入输出、多会话与结束建图 |
| [developer.md](developer.md) | 源码地图、关键数据结构、扩展点与优化方向 |
| [paper_vs_code.md](paper_vs_code.md) | 论文表述与当前实现的对应和差异 |
| [troubleshooting.md](troubleshooting.md) | 常见失败模式与排查顺序 |

## 约定

- 专业名词保留英文：IMU、LIO、BA、PGO、GBA、BTC、STD、TF、PointCloud2。
- 流程图用 Mermaid 绘制，公式、参数表和目录树仍用普通 Markdown。
- 坐标系：世界系 `camera_init`，机体 / IMU 系对应 TF 子坐标系 `aft_mapped`。
- 时间单位默认秒；点云 `curvature` 在本系统中存放相对扫描起点的时间。
- 本包只支持 **Ubuntu 24.04 + ROS 2 Jazzy**，雷达限定 **Livox Mid360(s)**。
