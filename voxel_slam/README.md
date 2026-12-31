# voxel_slam

ROS 2 Jazzy 版 Voxel-SLAM 建图组件，只支持 Livox Mid360(s)。算法流程：初始化 → LIO → 滑窗 Local BA → STD 回环 → 分层 GBA。

本包只支持 **Ubuntu 24.04 + ROS 2 Jazzy**。

## 目录

```
voxel_slam/
  src/voxel_slam_node.hpp/.cpp   ROS 2 component：参数、订阅、发布、TF，实现 SlamSink
  src/engine/                    VoxelSlamEngine 生命周期与 GBA 握手
  src/common/                    IMU 样本、SlamParams、运行时转发、ROS 参数读取
  src/core/                      引擎声明、配置初始化、运动初始化、多线程切图
  src/odometry/                  IMU EKF、预积分、SensorSync、LIO
  src/voxel_map/                 体素八叉树、Local BA、GBA
  src/descriptor/                BTC / STD 描述子
  src/loop_closure/              回环检测与位姿图
  src/io/                        SlamSink、点云解析、VisualPublisher、MapArchive
  config/mid360.yaml             Mid360(s) 参数
  launch/                        ROS 2 launch
  doc/                           算法、流程、参数与开发文档
```

算法、流程、策略和论文对照见 [`doc/README.md`](doc/README.md)。

## 依赖

- ROS 2 Jazzy：`rclcpp`、`rclcpp_components`、`sensor_msgs`、`geometry_msgs`、`nav_msgs`、`diagnostic_msgs`、`tf2_ros`、`pcl_conversions`
- PCL、Eigen、GTSAM（`package.xml` 中为 `eigen`、`libgtsam-dev`）。CMake 使用 `find_package(GTSAM)`

## 编译与启动

```bash
colcon build --packages-select voxel_slam
source install/setup.bash
ros2 launch voxel_slam vxlm_mid360.launch.py
```

launch 默认把 `VoxelSlamNode` 装入 `component_container_mt`。也可单独加载：

```bash
ros2 run rclcpp_components component_container_mt
ros2 component load /ComponentManager voxel_slam VoxelSlamNode --node-name voxelslam
```

或运行生成的独立进程（内部仍是同一 component，executor 为 `MultiThreadedExecutor`）：

```bash
ros2 run voxel_slam voxelslam --ros-args --params-file install/voxel_slam/share/voxel_slam/config/mid360.yaml
```

只订阅 `sensor_msgs/msg/PointCloud2`。点云需要 `timestamp` 字段：

- `timestamp` 为 float64 绝对纳秒
- `timestamp` 为 uint32 相对帧起点纳秒，话题默认 `/livox_points`

结束建图并做最终全局 BA：

```bash
ros2 param set /voxelslam finish true
```

`finish=true` 会排空回环队列并做最终全局 BA。卸载组件或析构节点时只停止工作线程，不再额外触发这次握手。缺 `timestamp` 或无效的点云帧会被丢弃。传感器队列大约保留 2 s 数据，超限丢最旧帧；算法线程空闲时会真正休眠。退化复位后会重新做 IMU 冷启动。重力已经接近世界 Z 轴时，初始化对齐不会再除零。当前帧体素数少于并行线程数时，切图、再切分和边缘化会退回单线程，不会整帧丢点。

## 主要接口

| 方向 | 名称 | 说明 |
| --- | --- | --- |
| 订阅 | `/livox/lidar` 或配置中的 `General.lid_topic` | `sensor_msgs/msg/PointCloud2`，需带 `timestamp` 字段 |
| 订阅 | `/livox/imu` 或配置中的 `General.imu_topic` | IMU |
| 发布 | `/map_scan`、`/map_cmap`、`/map_pmap`、`/map_init` | 当前扫描、当前地图、先前地图、初始化地图 |
| 发布 | `/map_path`、`/map_true` | 当前轨迹与先前轨迹（PointCloud2，给 RViz） |
| 发布 | `/voxel_slam/odometry` | `nav_msgs/msg/Odometry`，扫描结束时刻的位姿与体轴速度 |
| 发布 | `/voxel_slam/path` | `nav_msgs/msg/Path`，当前会话轨迹 |
| 发布 | `/diagnostics` | `diagnostic_msgs/msg/DiagnosticArray`，初始化 / 跟踪 / 退化 / 复位 / finish |
| TF | `camera_init` → `aft_mapped` | 当前估计位姿 |
| 参数 | `finish` | 置 true 后结束建图并做最终全局 BA |
| component | `VoxelSlamNode` | 插件名，库 `libvoxel_slam_component.so` |

参数文件见 `config/mid360.yaml`，由 `VoxelSlamNode` 读取后写入算法配置，例如 `General.lid_topic`。`General.save_path` 默认为空，存图前改成可写目录；构造时会补上末尾 `/`，并用 `std::filesystem::create_directories` 创建 `save_path/bagname`。`General.previous_map` 用于加载历史会话地图。订阅回调由 container 的 `MultiThreadedExecutor` 处理。节点实现 `SlamSink`，`VoxelSlamEngine` 在 `start()` 中启动里程计、回环和全局建图线程。

更完整的学习与开发材料在 `doc/`：系统概述、架构、算法、运行流程、回环与全局建图、参数调优、开发指南、论文对照和排障。
