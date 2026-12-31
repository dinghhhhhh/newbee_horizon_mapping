# newbee_core_map

本仓库建立目的是为了将主流优秀开源slam项目进行工程化改造，适配新的ROS2特性，充分挖掘其潜力，一般无理论创新，更注重工程优化与架构之美。

Newbee 的激光 / 视觉惯性建图仓库。里面有 Voxel-SLAM 量产建图，以及两条可独立运行的开源里程计链路和它们共用的预处理、去畸变、数学库。

| 链路 | 传感器 | 输出 | 入口包 |
| --- | --- | --- | --- |
| Voxel-SLAM | 点云 + IMU | 扫描、局部/全局地图、轨迹、TF | `voxel_slam` |
| FAST-LIO2 | Livox Mid-360 点云 + IMU | 位姿、路径、局部点云地图 | `fastlio_mapping` |
| FAST-LIVO2 | Livox Mid-360S 点云 + IMU + 相机 | 位姿、路径、彩色点云；可选 COLMAP / PCD | `fast_livo` |

两条链路都订阅标准消息：`sensor_msgs/PointCloud2`、`sensor_msgs/Imu`，FAST-LIVO2 再加 `sensor_msgs/Image`。点云必须带 `timestamp`（驱动 `xfer_format:=0`），字段为 `x y z intensity tag line timestamp`。

编译和节点只在 **Ubuntu 24.04 + ROS 2 Jazzy** 上验证。各包自己的接口、参数和算法说明见文末「进一步阅读」。

## 目录

```
newbee_core_map/
  voxel_slam/            Voxel-SLAM 建图组件：订点云/IMU，发布地图与轨迹
  navigation_map_server/       Nav2 占用栅格地图服务（学习用上游源码）
  pointcloud_map_loader/     点云地图加载与分块服务
  utils/                 公共点类型、Pose6D、SO(3)、ROS 时间
  vikit_common/          相机模型与视觉工具（FAST-LIVO2 用）
  livox_preprocess/      Mid-360 / Mid-360S PointCloud2 预处理
  lidar_undistort/       按 IMU 轨迹把点补偿到扫描结束时刻
  fast_lio2/             FAST-LIO2
    manifold_toolkit/    流形类型
    ikfom/               流形上的迭代卡尔曼滤波
    ikd_tree/            增量 k-d 树局部地图
    fast_lio_mapping/    激光-惯性里程计节点
  fast_livo2/            FAST-LIVO2
    livo_common/         滤波状态、测量包、带协方差的地图点
    livo_preprocess/     Mid-360S 预处理入口（转调 livox_preprocess）
    livo_imu/            IMU 初始化、预测、去畸变
    livo_voxel_map/      体素平面地图与 LIO 更新
    livo_vio/            稀疏直接法视觉前端
    fast_livo/           节点、launch、配置、RViz
```

会运行的节点是 `voxel_slam`、`navigation_map_server`、`fastlio_mapping` 和 `fast_livo`，其余都是库或地图服务。

## 包一览

### Voxel-SLAM

Voxel-SLAM 建图只保留 `voxel_slam`。定位节点与算法库留在 `newbee_core_localization`。

| 包 | 作用 |
| --- | --- |
| `voxel_slam` | ROS 2 组件 `VoxelSlamNode`：订 Mid360(s) 点云/IMU，跑 LIO、局部 BA、回环和 GBA，发布地图、轨迹和 TF |
| `pointcloud_map_loader` | 点云地图整图发布，以及 partial / differential / selected 分块服务；namespace `newbee::map_loader` |

接口、参数和存图步骤见各包 README。

### 公共库

| 包 | 作用 | 被谁使用 |
| --- | --- | --- |
| `utils` | 头文件库。点云类型 `PointCloudXYZI`、去畸变用的 `Pose6D`、`exp_so3` / `log_so3`、平面拟合、ROS 时间换算、日志颜色宏 | 预处理、去畸变、两条里程计 |
| `vikit_common` | 相机模型（Pinhole、Equidistant 等）、图像块、Homography、鲁棒核 | `livo_common`、`livo_vio`、`fast_livo` |
| `livox_preprocess` | 解析 Livox `PointCloud2`：盲区过滤、抽点、把绝对 `timestamp` 换成相对帧起点的毫秒并写入 `curvature`；可选按激光通道提面点 | `fastlio_mapping` 直接调用；FAST-LIVO2 经 `livo_preprocess` 调用 |
| `lidar_undistort` | 按 IMU 传播得到的 `Pose6D` 序列，把一帧点补偿到扫描结束时刻的雷达系。不改滤波器 | `fastlio_mapping`、`livo_imu` |

`livox_preprocess` 用两套配置保住两边原实现：`livoxLioConfig()` 给 FAST-LIO2，`livoxLivoConfig()` 给 FAST-LIVO2。差别在 tag 过滤、缺 `timestamp` 时是否丢帧、时间跳变修补等。Mid-360 / Mid-360S 是 4 路激光、非重复扫描，`line` 是通道号 0–3。

去畸变时，区间内的角速度和加速度：FAST-LIO 取 `IntervalTail`（区间末端），FAST-LIVO 取 `IntervalHead`（区间起点）。

### FAST-LIO2（`fast_lio2/`）

激光-惯性里程计。紧耦合迭代扩展卡尔曼滤波，局部地图用增量 k-d 树，直接对原始点做 scan-to-map。

| 包 | 作用 |
| --- | --- |
| `manifold_toolkit` | 流形工具，命名空间 `mtk`。提供 `vect`、`SO3`、`S2`，以及 `MTK_BUILD_MANIFOLD` 拼复合状态。协方差放在切空间上 |
| `ikfom` | 流形上的误差状态迭代卡尔曼滤波，类是 `esekfom::Esekf`。依赖 `manifold_toolkit`。只提供 `predict` / `update`，状态和运动模型写在节点包的 `use_ikfom.hpp` |
| `ikd_tree` | 增量 k-d 树。边插入、边按盒子删除、边做 k 近邻，用来维护 FAST-LIO 的局部地图 |
| `fastlio_mapping` | 唯一会跑的节点。源码目录是 `fast_lio2/fast_lio_mapping`。可执行文件 `fastlio_mapping`，节点名 `lidar_mapping_node`。订阅点云和 IMU，调用预处理、IMU 预测、去畸变、ikd-Tree 匹配和地图更新，发布里程计与点云 |

`fastlio_mapping` 直接依赖 `ikd_tree`、`ikfom`、`utils`、`livox_preprocess`、`lidar_undistort`。`manifold_toolkit` 由 `ikfom` 引进来。

### FAST-LIVO2（`fast_livo2/`）

激光-惯性-视觉里程计。同一套 19 维误差状态迭代卡尔曼滤波里，IMU 做预测，体素平面地图提供点到面约束，图像块光度误差在几何退化时补纹理。

| 包 | 作用 |
| --- | --- |
| `livo_common` | 头文件库。`FilterState`（19 维名义状态与协方差）、`ScanMeasurement`、带协方差的 `CovariancePoint`、日志宏。另外五个 LIVO 包都依赖它 |
| `livo_preprocess` | 只保留 `Mid360sPreprocessor` 这个名字，构造时固定 `livoxLivoConfig()`，实现在 `livox_preprocess` |
| `livo_imu` | IMU 静止初始化、误差状态前向传播，以及调用 `lidar_undistort` 做运动去畸变。关掉 IMU 时走匀速模型 |
| `livo_voxel_map` | 体素八叉树平面地图，以及 LIO 的点到面迭代更新。视觉前端也读这里的平面法向 |
| `livo_vio` | 稀疏直接法视觉前端。不提描述子，用图像块光度误差约束位姿和曝光倒数。激光点提供深度和法向 |
| `fast_livo` | 节点包。可执行文件 `fast_livo_mapping`，节点名 `fastLivoMapping`。负责订阅、时间同步、按模式切 LIO / VIO、发布和存图 |

依赖是单向的：`livo_common` → 预处理 / IMU / 体素地图 → 视觉 → 节点。LIO 和 VIO 仍在同一进程里改同一份 `FilterState`。

启动时由开关选定模式，运行中不改：

- **LIVO**：雷达 + IMU + 图像。按图像时刻切开扫描，先 LIO 再 VIO
- **ONLY_LIO**：雷达 + IMU。等一整帧再做一次 LIO
- **ONLY_LO**：只有雷达。匀速模型去畸变，仍走 LIO 匹配

## 包之间的关系

```mermaid
flowchart TB
  subgraph shared [公共库]
    utils
    vikit_common
    livox_preprocess
    lidar_undistort
  end

  subgraph lio [FAST-LIO2]
    manifold_toolkit --> ikfom
    ikd_tree
    fastlio_mapping
  end

  subgraph livo [FAST-LIVO2]
    livo_common
    livo_preprocess
    livo_imu
    livo_voxel_map
    livo_vio
    fast_livo
  end

  utils --> livox_preprocess
  utils --> lidar_undistort
  utils --> fastlio_mapping
  utils --> livo_common
  utils --> fast_livo

  livox_preprocess --> fastlio_mapping
  livox_preprocess --> livo_preprocess
  lidar_undistort --> fastlio_mapping
  lidar_undistort --> livo_imu

  ikd_tree --> fastlio_mapping
  ikfom --> fastlio_mapping

  vikit_common --> livo_common
  vikit_common --> livo_vio
  vikit_common --> fast_livo

  livo_common --> livo_imu
  livo_common --> livo_voxel_map
  livo_common --> livo_vio
  livo_voxel_map --> livo_vio

  livo_preprocess --> fast_livo
  livo_imu --> fast_livo
  livo_voxel_map --> fast_livo
  livo_vio --> fast_livo
  livo_common --> fast_livo
```

两条链路共用预处理和去畸变，滤波、地图和节点各自独立：

| | FAST-LIO2 | FAST-LIVO2 |
| --- | --- | --- |
| 点云解析 | `livox_preprocess` + `livoxLioConfig()` | `livo_preprocess` → `livox_preprocess` + `livoxLivoConfig()` |
| 运动去畸变 | `lidar_undistort`，`IntervalTail` | `livo_imu` 调用 `lidar_undistort`，`IntervalHead` |
| 滤波器 | `ikfom`，状态含外参，切空间 23 维，重力用 `S2` | 自实现 19 维误差状态，含曝光倒数 |
| 地图 | `ikd_tree` 点云局部地图 | `livo_voxel_map` 体素平面八叉树 |
| 视觉 | — | `livo_vio` + `vikit_common` |

## 一帧数据怎么走

两条链路的前半段相同：驱动给出带逐点时间的点云，预处理写入 `curvature`，IMU 传播后把点补偿到扫描（或切段）结束时刻。

**FAST-LIO2**

1. `livox_preprocess` 解析一帧 `PointCloud2`
2. IMU 时间盖过本帧结束时刻后，`ImuProcess` 做静止初始化或按间隔 `predict`
3. `lidar_undistort` 把点补到帧末雷达系
4. 体素降采样后，在 `ikd_tree` 里找 5 个近邻拟合平面
5. `ikfom` 用点到面残差迭代更新
6. 新点插入局部地图；靠近地图盒子边缘时平移盒子并删掉滑出的点

**FAST-LIVO2**

1. `Mid360sPreprocessor` 解析点云；图像按时间入队
2. `syncPackages` 按模式组一包：LIVO 时按图像时刻切开扫描
3. `livo_imu` 传播 `FilterState`；LIO 段再去畸变
4. `livo_voxel_map` 匹配平面并更新姿态、位置，再把点写入体素地图
5. LIVO 模式下，同一拍随后用当前图像和上一拍留下的世界系点做 `livo_vio` 光度更新
6. `fast_livo` 发布里程计、路径，以及强度或彩色点云

## 编译

在 `newbee_meta` 工作空间根目录（本仓库位于 `src/newbee_core_map`）：

```bash
source /opt/ros/jazzy/setup.bash
cd /path/to/newbee_meta
colcon build --packages-up-to fastlio_mapping fast_livo voxel_slam
source install/setup.bash
```

只编其中一条链路时，把 `--packages-up-to` 换成对应节点包即可。colcon 会按 `package.xml` 把依赖库一起编上。Voxel-SLAM 也可单独：

```bash
colcon build --packages-select voxel_slam
```

系统依赖：PCL ≥ 1.8、Eigen ≥ 3.3.4；FAST-LIVO2 还需要 OpenCV ≥ 4.2 和 Sophus；Voxel-SLAM 另需 GTSAM。运行时需要单独启动 Livox 驱动，并发布带 `timestamp` 的 `PointCloud2`。

## 启动

先启动驱动，再启动对应节点。播 bag 时节点加 `use_sim_time:=true`，`ros2 bag play` 加 `--clock`。

Voxel-SLAM：

```bash
ros2 launch voxel_slam vxlm_mid360.launch.py
```

FAST-LIO2 的节点包名是 `fastlio_mapping`，配置在 `fast_lio2/fast_lio_mapping/config/mid360.yaml`，默认话题 `/lidar_0/pointcloud`、`/lidar_0/imu`。启动文件是 `launch/mapping.launch.py`。当前这两个 launch 文件里查找的包名仍是 `fast_lio`，需要先改成 `fastlio_mapping`，再执行：

```bash
ros2 launch fastlio_mapping mapping.launch.py
```

FAST-LIVO2（配置 `fast_livo/config/mid360s.yaml` 与 `camera_pinhole.yaml`，默认话题 `/livox/lidar`、`/livox/imu`、`/left_camera/image`）：

```bash
ros2 launch fast_livo mapping_mid360s.launch.py
```

话题、外参、存图和常见问题分别写在 [fast_lio2/README.md](fast_lio2/README.md) 和 [fast_livo2/README.md](fast_livo2/README.md)。

## 进一步阅读

| 文档 | 内容 |
| --- | --- |
| [voxel_slam/README.md](voxel_slam/README.md) | Voxel-SLAM 建图组件 |
| [voxel_slam/doc/README.md](voxel_slam/doc/README.md) | Voxel-SLAM 算法、流程与参数 |
| [pointcloud_map_loader/README.md](pointcloud_map_loader/README.md) | 点云地图加载与分块服务 |
| [pointcloud_map_loader/docs/architecture.md](pointcloud_map_loader/docs/architecture.md) | 整图发布与分块服务 |
| [pointcloud_map_loader/docs/pointcloud_map.md](pointcloud_map_loader/docs/pointcloud_map.md) | PCD、metadata、按需加载 |
| [pointcloud_map_loader/docs/nodes.md](pointcloud_map_loader/docs/nodes.md) | 参数、话题与服务 |
| [pointcloud_map_loader/docs/source.md](pointcloud_map_loader/docs/source.md) | 目录、类和调用关系 |
| [navigation_map_server/README.md](navigation_map_server/README.md) | Nav2 占用栅格地图服务 |
| [navigation_map_server/doc/architecture.md](navigation_map_server/doc/architecture.md) | map_io / map_server / map_saver 分层 |
| [navigation_map_server/doc/map_io.md](navigation_map_server/doc/map_io.md) | YAML、map mode、加载与保存 |
| [navigation_map_server/doc/nodes.md](navigation_map_server/doc/nodes.md) | Lifecycle、话题与服务 |
| [navigation_map_server/doc/source.md](navigation_map_server/doc/source.md) | 目录、类和调用关系 |
| [livox_preprocess/README.md](livox_preprocess/README.md) | 点字段、两套预处理配置 |
| [lidar_undistort/README.md](lidar_undistort/README.md) | 去畸变接口与补偿公式 |
| [fast_lio2/README.md](fast_lio2/README.md) | FAST-LIO2 编译、实机、输出、参数 |
| [fast_lio2/fast_lio_mapping/README.md](fast_lio2/fast_lio_mapping/README.md) | 节点数据流与 23 维状态 |
| [fast_lio2/ikd_tree/README.md](fast_lio2/ikd_tree/README.md) | 增量 k-d 树 |
| [fast_lio2/ikfom/README.md](fast_lio2/ikfom/README.md) | 流形迭代卡尔曼 |
| [fast_lio2/manifold_toolkit/README.md](fast_lio2/manifold_toolkit/README.md) | 流形类型与复合状态 |
| [fast_livo2/README.md](fast_livo2/README.md) | FAST-LIVO2 编译、实机、输出、参数 |
| [fast_livo2/doc/algorithm.md](fast_livo2/doc/algorithm.md) | 状态、IMU、LIO、VIO 公式 |
| [fast_livo2/doc/dataflow.md](fast_livo2/doc/dataflow.md) | 三种模式与时间同步 |
| [fast_livo2/doc/source.md](fast_livo2/doc/source.md) | 源码目录与类 |
| [fast_livo2/doc/parameters.md](fast_livo2/doc/parameters.md) | yaml 参数表 |

FAST-LIVO2 各库包的接口：

| 文档 | 内容 |
| --- | --- |
| [fast_livo2/livo_common/README.md](fast_livo2/livo_common/README.md) | 滤波状态、测量包、地图点 |
| [fast_livo2/livo_preprocess/README.md](fast_livo2/livo_preprocess/README.md) | Mid-360S 预处理入口 |
| [fast_livo2/livo_imu/README.md](fast_livo2/livo_imu/README.md) | IMU 初始化、预测、去畸变 |
| [fast_livo2/livo_voxel_map/README.md](fast_livo2/livo_voxel_map/README.md) | 体素地图与 LIO 更新 |
| [fast_livo2/livo_vio/README.md](fast_livo2/livo_vio/README.md) | 直接法视觉前端 |
| [fast_livo2/fast_livo/README.md](fast_livo2/fast_livo/README.md) | 节点、同步与发布 |
