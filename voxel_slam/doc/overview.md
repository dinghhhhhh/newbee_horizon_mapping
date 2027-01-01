# 系统概述

Voxel-SLAM 是一套完整的 LiDAR-inertial SLAM：在实时估计当前状态的同时，持续修正局部地图和全局地图。论文把它拆成五个模块，并让它们共用同一种自适应体素地图。

## 要解决的问题

纯 LiDAR odometry / LIO 通常只做 **短时** scan-to-map，地图只累加、不回头修正，漂移会累积。完整 SLAM 还需要：

1. 用最近一段时间的多帧观测做局部优化，压住中期漂移。
2. 识别曾经到过的地方，用回环把长期漂移拉回来。
3. 把多次建图会话对齐到同一世界系。
4. 在会话结束后再做全局一致性优化。

论文把这四类约束分别称为 short-term、mid-term、long-term、multi-map data association。

## 五个模块

```mermaid
flowchart TD
  sensors[LiDAR + IMU] --> init[初始化]
  init --> odom[里程计]
  odom --> localMap[局部建图]
  localMap --> loop[回环]
  loop --> gba[全局建图]
  odom --> voxelMap[自适应体素地图]
  localMap --> voxelMap
  loop --> voxelMap
```

| 模块 | 数据关联 | 作用 |
| --- | --- | --- |
| 初始化 | 短时窗口内的 LiDAR-inertial BA | 估计初始状态、重力、局部地图；支持非静止起步 |
| 里程计 | 当前帧对局部地图 | 尽快给出当前位姿，并检测连续退化 |
| 局部建图 | 滑动窗口内多帧 + IMU 预积分 | 同时修正窗口状态和局部地图 |
| 回环 | 当前 / 历史会话关键帧 | 检测重访，PGO 修正轨迹，重建局部地图 |
| 全局建图 | 关键帧 → 子图 → 全局 | 分层 BA，提高单会话和多会话地图一致性 |

## 四种数据关联在本系统中的落点

| 类型 | 论文含义 | 本仓库实现 |
| --- | --- | --- |
| Short-term | 当前扫描对地图，尽快估当前运动 | `lioStateEstimation`：点到平面 IEKF |
| Mid-term | 最近多帧联合优化状态和地图 | 窗口满后 `LiBaOptimizer::dampingIter` |
| Long-term | 历史扫描形成全局一致地图 | STD 回环 + GTSAM ISAM2 + 关键帧回载 |
| Multi-map | 多次会话对齐合并 | `General.previous_map` 加载历史会话，跨会话回环后拼图 |

## 本仓库相对上游的范围

当前 `voxel_slam` 是 ROS 2 Jazzy 组件化实现，算法骨架来自 HKU-MARS Voxel-SLAM，但做了这些约束：

- 只接收 `sensor_msgs/msg/PointCloud2`，不再支持 Livox `CustomMsg`。
- 雷达限定 Mid360(s)，点云必须带 `timestamp`。
- ROS 接口集中在 `VoxelSlamNode`；算法核心是 `VoxelSlamEngine`。
- 默认以 `component_container_mt` 加载 `VoxelSlamNode`。

论文实验覆盖 Hesai、Avia、HDL-32E 等多种雷达。本仓库的描述子参数、盲区和外参按 Mid360(s) 配置，换传感器时不能直接沿用论文表格里的误差数字。

## 运行时你实际看到的东西

启动后系统会：

1. 用前若干帧 IMU 估计重力尺度和方向。
2. 攒满 `LocalBA.win_size` 帧后做运动初始化。
3. 初始化成功后进入 LIO + 滑窗 BA。
4. 边缘化出的扫描进入回环线程，生成关键帧并检索 STD。
5. 关键帧进入全局建图线程，在线做 keyframe BA。
6. `finish=true` 后做最终 PGO / top-down，并可选落盘。

更细的线程和话题见 [architecture.md](architecture.md)，逐步流程见 [pipeline.md](pipeline.md)。
