# 论文与实现对照

阅读论文时，用本表把公式和模块映射到当前仓库。若两者冲突，以源码为准。

## 模块映射

| 论文 | 代码 |
| --- | --- |
| Initialization | `VoxelSlamEngine::initialization` + `MotionInitializer::motionInit` |
| Odometry | `ImuEkf::process` + `VoxelSlamEngine::lioStateEstimation` |
| Local mapping | `OdometryFrontend::run` 中窗口满后的 BA / 边缘化 |
| Loop closure | `LoopCloser::run` |
| Global mapping | `GlobalMapper::run` + `topDownProcess` |
| Adaptive voxel map | `OctoTree` / `OctreeGBA` / STD 内部体素 |
| LiDAR-inertial BA | `LiBaOptimizer` / `LiBaOptimizerGravity` |
| BTC | `StdManager`，参数在 `btc_config.cpp` |
| HBA | `hbaAddEdge` 的 bottom-up，加上 `topDownProcess` |

## 一致的部分

- 状态包含 `R, p, v, bg, ba`，重力在初始化中估计
- 三线程：前端、回环、全局建图
- 数据金字塔：扫描、关键帧、子图
- 局部 BA 窗口 10
- 全局 keyframe BA 窗口 10、步长 5
- 退化后重启新会话，再靠跨会话回环重定位
- 回环后用最后一帧修正量更新图外状态
- 全局优化分 bottom-up BA 和 top-down PGO

## 需要注意的差异

### 传感器与 ROS

论文系统面向多种 LiDAR。本仓库只保留 Mid360(s) `PointCloud2`，并已改成 ROS 2 component。论文不讨论 ROS 2 组件生命周期。

### 初始化时长

论文写当前实现约 1 s。代码用 `win_size = 10` 帧，在 10 Hz 雷达上大约就是 1 s。若雷达频率不是 10 Hz，初始化时长会跟着变，而不是固定 1 s。

### 初始化粗估计

论文说先用 FAST-LIO 风格 LIO 给 BA 初值。代码在初始化阶段用的是 KD-tree 点到平面 IEKF，不是完整体素地图 LIO。体素地图在 `motionInit` 里才反复重建。

### 重力是否一直固定

论文说初始化完成后重力固定。代码在首次跨会话回环后会设 `g_update_`，下一轮局部 BA 改用 `LiBaOptimizerGravity` 再估一次重力。这是实现上的额外策略。

### 平面阈值

论文实验写 `λ3 / λ2 < 1/16`。代码判定是：

```text
λ_min < min_eigen_value
且 λ_min / λ_max < 1 / yaml_thre
```

Mid360 配置的 yaml 值是 4，对应比值 0.25，并且还要过 `min_eigen_value`。不要把论文的 `1/16` 直接填进 YAML。

### 关键帧条件

论文示例：相对上一关键帧位移 `> 0.5 m` 或转角 `> 5°`。代码跳过条件是位移 `< 0.1 m` **且** 转角 `< 5°`。也就是说，转了 6° 即使几乎没平移也会生成关键帧；只平移 0.2 m 也会生成。

### 局部地图范围

论文 `L_m = 1000 m`。代码按行程差 `jour - voxel.jour < 700` 回收体素，不是严格的 1000 m 欧氏球。

### 回环描述子名称

论文统一称 BTC。仓库文件和类型仍大量使用 STD 命名，这是同一作者线的前作 / 实现名，不代表换了一套完全不同的检索算法。

### 漂移比

论文举例漂移比阈值约 1%。代码里：

- 当前会话用 `Loop.ratio_drift`，Mid360 配置为 0.01
- 再次跨会话写死 `0.05`
- 第一次跨会话不做漂移比

### 退化阈值

论文附录用平面法向矩阵最小特征值。代码至少有三处不同阈值：

| 位置 | 阈值 |
| --- | --- |
| LIO `lioStateEstimation` | 14 |
| 初始化 `motionInit` | 15 |
| 回环 ICP `icpNormal` | `Loop.icp_eigval`，Mid360 为 9 |

### 复位原点

论文只说新原点远离当前会话。代码把复位后位置设为 `(0, 0, 30)`。

### 全局 BA 迭代

在线 keyframe BA 固定 `max_iter = 1`。会话结束的全局 BA 才使用 `GBA.total_max_iter`。

## 论文实验数字怎么用

论文 Table II–VI 的 ATE 和耗时来自 Hilti、MARS-LVIG、UrbanNav 和作者自采数据，硬件与雷达都与当前 Mid360 部署不同。这些数字适合理解“局部 BA / 回环 / GBA 各自贡献了什么”，不适合作为本仓库在 Mid360 上的验收指标。

若要复现论文结论，需要：

- 对应数据集和雷达驱动
- 按室内 / 室外 / 高空切换体素和降采样
- 打开回环与全局建图
- 用同一套评估脚本算 ATE

本仓库当前目标是 Mid360 在线建图，不是论文基准复现包。
