# fast_livo

FAST-LIVO2 的 ROS 2 节点包。可执行文件是 `fast_livo_mapping`，节点名 `fastLivoMapping`。

工程总说明、启动步骤和输出话题见 [../README.md](../README.md)。一帧怎么切见 [../doc/dataflow.md](../doc/dataflow.md)。

## 职责

本包负责 ROS 接口和主循环，估计本身在另外几个包里：

| 模块 | 包 |
| --- | --- |
| 点云解析 | `livo_preprocess`（实现位于工作空间 `livox_preprocess`） |
| IMU 预测与去畸变 | `livo_imu` |
| 体素地图与 LIO 更新 | `livo_voxel_map` |
| 直接法视觉更新 | `livo_vio` |
| 公共状态与测量 | `livo_common` |

`LivMappingNode::run`：`spin_some` 收消息 → `syncPackages` 组一包 → `processImu` → 按 `lio_vio_flg` 进入 LIO 或 VIO。同步失败则休眠。

## 文件

| 文件 | 内容 |
| --- | --- |
| `src/main.cpp` | 创建节点并进入 `run` |
| `include/fast_livo/liv_mapping_node.h` | `LivMappingNode` |
| `src/liv_mapping_node.cpp` | 参数、组件初始化、主循环、LIO / VIO 调度、高频 IMU 推算 |
| `src/liv_sync.cpp` | 雷达 / IMU / 图像回调，以及按模式组包 |
| `src/liv_publish.cpp` | 里程计、TF、彩色点云、PCD |
| `include/fast_livo/camera_loader.h` | 从节点参数构造 vikit 相机 |
| `config/mid360s.yaml` | 雷达、IMU、外参、LIO / VIO 开关 |
| `config/camera_pinhole.yaml` | 相机内参 |
| `launch/mapping_mid360s.launch.py` | 启动节点、RViz、可选图像转发 |
| `rviz_cfg/fast_livo2.rviz` | RViz 配置 |
| `scripts/colmap_output.sh` | 启动时清空并重建 COLMAP 输出目录 |
| `scripts/mesh.py` | 用保存的 PCD 做离线网格重建 |

## 模式

启动时由开关决定，运行中不改：

```text
img_en && lidar_en  →  LIVO
否则 imu_en         →  ONLY_LIO
否则                →  ONLY_LO
```

- **LIVO**：图像时刻切开雷达。当前段 `curvature` 相对上次 LIO 时刻，下一段留给后续。先 LIO 再 VIO。
- **ONLY_LIO**：等一整帧雷达和覆盖到帧末的 IMU，做一次 LIO。
- **ONLY_LO**：不传播 IMU，`lio_vio_flg = LO`，仍走 `handleLio`。

## 回调

- **雷达** `lidarPclCbk`：时间回退则清空缓冲。`Mid360sPreprocessor` 处理后入队。
- **IMU** `imuCbk`：第一帧雷达到来之前丢弃。时间戳减去 `imu_time_offset`。`uav.imu_rate_odom` 打开时另存一份给高频推算。
- **图像** `imgCbk`：时间戳加上 `img_time_offset`。间隔小于 0.02 秒则丢弃。转成 BGR 后入队。曝光中心在同步时再加 `exposure_time_init`。

默认订阅：

| 传感器 | 话题 | 类型 |
| --- | --- | --- |
| Mid-360S | `/livox/lidar` | `sensor_msgs/msg/PointCloud2` |
| IMU | `/livox/imu` | `sensor_msgs/msg/Imu` |
| 相机 | `/left_camera/image` | `sensor_msgs/msg/Image` |

## LIO / VIO 调度

**`handleLio`**：降采样 → 首帧建体素地图 → `VoxelMapManager::stateEstimation` → 把状态拷回 `state_` → 刷新点协方差并 `updateVoxelMap` → 发布里程计。LIVO 下世界系点留给随后的 VIO。

**`handleVio`**：用 `pv_list_` 和当前图像调用 `VioManager::processFrame`，然后发布彩色点云和 `/rgb_img`。

`uav.imu_rate_odom` 为 true 时，4 ms 定时器从最近一次 EKF 状态出发，用最新 IMU 把位姿推到当前时刻，发布 `/LIVO2/imu_propagate`。这条路径只积分名义状态，不改协方差。

## 启动

```bash
source /opt/ros/jazzy/setup.bash
cd /path/to/newbee_horizon_mapping
colcon build --packages-up-to fast_livo
source install/setup.bash
ros2 launch fast_livo mapping_mid360s.launch.py
```

| launch 参数 | 默认 | 作用 |
| --- | --- | --- |
| `use_sim_time` | `false` | 播 bag 时打开 |
| `rviz` | `true` | 是否启动 RViz2 |
| `republish` | `true` | 把 compressed 图像转到 `/left_camera/image` |

`ROOT_DIR` 编译时写成 `fast_livo2/` 工程根目录。运行时日志在 `fast_livo2/runtime_log/`。

## 依赖

`livo_common`、`livo_preprocess`、`livo_imu`、`livo_voxel_map`、`livo_vio`，以及 `rclcpp`、`cv_bridge`、`image_transport`、`tf2_ros`、PCL、OpenCV。运行还需要 Livox 驱动发布带 `timestamp` 的 `PointCloud2`。
