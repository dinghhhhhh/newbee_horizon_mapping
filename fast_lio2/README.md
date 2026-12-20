# FAST-LIO 中文快速上手（ROS 2 分支）

FAST-LIO（Fast LiDAR-Inertial Odometry）是香港大学 MaRS 实验室的激光-惯性里程计。它用紧耦合的迭代扩展卡尔曼滤波，把激光点云和 IMU 融合在一起，适合快速运动、噪声大或几何退化的场景。本仓库是 FAST-LIO 2：用 [ikd-Tree](https://github.com/hku-mars/ikd-Tree) 做增量建图，可以直接对原始点做 scan-to-map，不必先提特征。

本文档对应当前仓库里的 ROS 2 源码。论文：

- [FAST-LIO2: Fast Direct LiDAR-inertial Odometry](https://arxiv.org/abs/2107.06829)
- [FAST-LIO（arXiv）](https://arxiv.org/abs/2010.08196)

仓库根目录是 colcon 工作空间，里面有四个功能包：

| 包 | 角色 | 包内说明 |
| --- | --- | --- |
| `ikd_tree` | 增量 k-d 树 | [ikd_tree/README.md](ikd_tree/README.md) |
| `manifold_toolkit` | 流形类型和复合流形，头文件库 | [manifold_toolkit/README.md](manifold_toolkit/README.md) |
| `ikfom` | 流形上的迭代卡尔曼滤波，头文件库，依赖 `manifold_toolkit` | [ikfom/README.md](ikfom/README.md) |
| `fast_lio` | 里程计节点，依赖 `ikd_tree`、`ikfom`，以及工作空间里的 `livox_preprocess`、`lidar_undistort` | [fast_lio/README.md](fast_lio/README.md) |

可执行文件是 `fastlio_mapping`。平时用 `fast_lio/launch/mapping.launch.py`，需要 gdb 时用 `fast_lio/launch/gdb_debug.launch.py`。配置是 `fast_lio/config/mid360.yaml`。节点内部的数据流、源码文件和状态定义见 [fast_lio/README.md](fast_lio/README.md)。

## 1. 环境

| 依赖 | 版本 |
| --- | --- |
| Ubuntu | 24.04 |
| ROS 2 | Jazzy。`fast_lio` 只在这个发行版上编译 |
| PCL | >= 1.8，apt 自带即可 |
| Eigen | >= 3.3.4，apt 自带即可 |

Livox 雷达由单独启动的驱动节点发布 `sensor_msgs/PointCloud2` 和 `sensor_msgs/Imu`，本节点只订阅这两个标准消息。

x86_64 上，CPU 核心数大于 4 时会打开多线程近邻搜索（`MP_EN`，3 核）；4 核时用 2 核。其他架构关闭多线程。

## 2. 编译

在本仓库根目录编译。`fast_lio` 依赖 `ikd_tree` 和 `ikfom`，`ikfom` 再依赖 `manifold_toolkit`，colcon 会按依赖顺序一起编：

```bash
cd /path/to/learning_fast_lio
rosdep install --from-paths . --ignore-src -y
colcon build --symlink-install
source install/setup.bash
```

使用自编译 PCL 时，在 `~/.bashrc` 里设置 `export PCL_ROOT=/你的/PCL路径`。

`fast_lio/CMakeLists.txt` 把 `ROOT_DIR` 定成 **fast_lio 包的源码目录**。运行日志写到 `fast_lio/runtime_log/`，不随 install 空间走。

## 3. 启动

先在本仓库根目录 `source install/setup.bash`，再启动：

```bash
ros2 launch fast_lio mapping.launch.py
```

配置只有 `fast_lio/config/mid360.yaml`。`config_file` 默认就是它。

| launch 参数 | 默认 | 作用 |
| --- | --- | --- |
| `config_file` | `mid360.yaml` | `config_path` 下的 yaml 文件名 |
| `config_path` | 包内 `share/fast_lio/config` | yaml 所在目录，可指到自己的配置 |
| `rviz` | `true` | 是否启动 RViz2 |
| `rviz_cfg` | `share/fast_lio/rviz/fastlio.rviz` | RViz 配置 |
| `use_sim_time` | `false` | 为 true 时使用 `/clock`。播 bag 时打开 |

关掉 RViz：

```bash
ros2 launch fast_lio mapping.launch.py rviz:=false
```

用 gdb 启动同一节点，参数仍然读 `mid360.yaml`，不另开 RViz：

```bash
ros2 launch fast_lio gdb_debug.launch.py
```

IMU 和雷达必须时间同步。每个点都要带 `timestamp`，否则运动去畸变会失效。点云缺少该字段时，PCL 会打印找不到 `timestamp`。

外参已知时，把对应 yaml 里的 `mapping.extrinsic_estimation_enable` 设为 `false`。在线估计只适合初值接近真值的情况；严格初始化请用 [LI-Init](https://github.com/hku-mars/LiDAR_IMU_Init)。

外参定义：**雷达在 IMU 坐标系下的位姿**（IMU 是基准）。`extrinsic_T` 是平移（米），`extrinsic_R` 是 3×3 旋转矩阵，按行展开。

## 4. 播包

包需要是 ROS 2 格式，并带 `--clock` 播放。ROS 1 bag 的转换见 [rosbags：Convert rosbag versions](https://ternaris.gitlab.io/rosbags/topics/convert.html)。点云必须是 MID-360 的 `PointCloud2`，字段包含 `timestamp`。

```bash
ros2 launch fast_lio mapping.launch.py use_sim_time:=true
# 另一个终端
ros2 bag play 你的bag目录 --clock
```

里程计时间不动时，先确认 launch 带了 `use_sim_time:=true`，并且 `ros2 bag play` 带了 `--clock`。

## 5. 实机

只支持 Livox MID-360。节点订阅 `sensor_msgs/PointCloud2`，点字段需要 `x y z intensity tag line timestamp`。`timestamp` 是驱动写入的绝对时间（纳秒），节点用它相对消息头的差值做运动去畸变，换算成毫秒后写进 `curvature`。

```bash
# 终端 1：驱动单独启动，发布 PointCloud2
ros2 launch livox_ros_driver2 rviz_MID360_launch.py
# 终端 2
ros2 launch fast_lio mapping.launch.py
```

`fast_lio/config/mid360.yaml` 订阅 `/lidar_0/pointcloud` 和 `/lidar_0/imu`。代码在没有这份 yaml 时的缺省话题是 `/livox/lidar` 和 `/livox/imu`。盲区 0.5 m，视场角参数是 360°（当前匹配和滑窗都不用这个角，见第 8 节），最远距离 100 m，外参平移 `[-0.011, -0.02329, 0.04412]`，在线估计外参打开。激光通道数 `scan_line` 是 4。驱动的 `xfer_format` 需要是 `0`，这样点云才是带 `timestamp` 的 `PointCloud2`。改帧率时，改驱动里的 `publish_freq` 后重新编译驱动。驱动若仍发布 `/livox/lidar`、`/livox/imu`，改 yaml 里的话题，或在 launch 里做重映射。

外接 IMU 时，改 `common.lid_topic`、`common.imu_topic`，并填入实测外参。

没有硬件同步时，可以把 `common.time_sync_enable` 设为 `true`。点云回调里，若还没对齐过，且雷达头时间与最近一帧 IMU 相差超过 1 秒，就记下 `雷达时间 + 0.1 − IMU 时间`。之后的 IMU 回调在这个差值绝对值大于 0.1 秒时，用原始 IMU 时间加上该差值，并盖掉下面的固定偏移。精度有限，只在确实无法做外部同步时打开。

`time_offset_lidar_to_imu`（秒）从每个 IMU 时间戳里减去，雷达时间不动。不确定就保持 `0.0`。软件对齐一旦生效，这条固定偏移不再作用到后续 IMU。

## 6. 输出

可执行文件是 `fastlio_mapping`，ROS 节点名是 `lidar_mapping_node`。话题名在代码里写死，带前导 `/`，不随节点名改变。

| 话题 | 类型 | 何时发布 |
| --- | --- | --- |
| `/odometry` | `nav_msgs/msg/Odometry` | 每帧。`frame_id=camera_init`，`child_frame_id=body`。6×6 位姿协方差取自滤波协方差的位置和姿态块，但行列对调：消息前三维是姿态（误差状态下标 3–5），后三维是位置（下标 0–2） |
| `/path` | `nav_msgs/msg/Path` | `publish.path_enable` 为 true 时，每 10 帧追加一个位姿 |
| `/cloud_registered` | `sensor_msgs/msg/PointCloud2` | `publish.scan_publish_enable` 为 true。世界系，`frame_id=camera_init` |
| `/cloud_registered_body` | `sensor_msgs/msg/PointCloud2` | 上面打开，且 `scan_bodyframe_publish_enable` 为 true。IMU 机体系，`frame_id=body` |
| `/cloud_effected` | `sensor_msgs/msg/PointCloud2` | `publish.effect_map_enable` 为 true。参与匹配的有效点，世界系 |
| `/lidar_map` | `sensor_msgs/msg/PointCloud2` | `publish.map_enable` 为 true。每 1 秒发布一次累积点云，世界系 |
| TF `camera_init` → `body` | — | 与里程计同一时刻 |

`camera_init` 是第一帧 IMU 所在的世界系，`body` 是当前 IMU 系。

`dense_publish_enable` 为 false 时，`/cloud_registered` 和 `/lidar_map` 使用降采样后的点。

## 7. 保存点云地图

退出时会调用 `saveScansOnExit`。它只在 `pcd_save_enable` 为 true、且 `pcl_wait_save_` 里有点时，才把点云写到 `fast_lio/pcd/scans.pcd`。当前没有任何代码往 `pcl_wait_save_` 里加点，所以 Ctrl+C 不会得到这份文件。`pcd_save.interval` 仍会被读入，然后丢掉。

可用的存图路径是服务 `/map_save`（`std_srvs/srv/Trigger`）：

1. `publish.map_enable: true`：每秒把一帧世界系点云累进内存，并发布 `/lidar_map`。`mid360.yaml` 打开。代码缺省是 false。
2. `pcd_save.pcd_save_enable: true`：允许服务写盘。`mid360.yaml` 是 true。代码缺省是 false；为 false 时服务返回失败，消息是 `Map save disabled.`
3. 调用服务后，点云写到参数 `map_file_path`。`mid360.yaml` 是 `./test.pcd`，相对**启动 launch 时的工作目录**，不是包目录。代码缺省是空字符串。

```bash
ros2 service call /map_save std_srvs/srv/Trigger
pcl_viewer test.pcd
```

`pcd_save_enable` 打开但 `map_enable` 没开时，服务仍返回成功，写出去的是空点云。累积发生在内存里，长序列会占用内存并影响实时性。只看里程计时保持 `map_enable: false`。

`pcl_viewer` 里按 `1`–`5` 切换着色：随机、X、Y、Z、强度。

## 8. 常用参数

参数全部来自 yaml，launch 只额外传入 `use_sim_time`。ROS 2 参数名用 `.` 而不是 `/`。

**话题与时间**（`common.*`）

- `lid_topic`、`imu_topic`
- `time_sync_enable`：雷达与 IMU 相差超过 1 秒时记一次差值，之后加到 IMU 时间上。见第 5 节
- `time_offset_lidar_to_imu`：每个 IMU 时间戳减去的固定偏移。软件对齐生效后不再使用

**预处理**（`preprocess.*`）

- `blind`：盲区半径（米），更近的点丢弃。`mid360.yaml` 默认 0.5
- `scan_line`：激光通道数，Mid-360 为 4。`mid360.yaml` 默认 4

**建图**（`mapping.*`）

- `fov_degree`：会读入，并算出 `min(fov_degree + 10, 179.9)` 的半角余弦。当前匹配和地图滑动都不用这个值
- `det_range`：最远使用距离（米）。雷达离局部地图盒子某一面的距离小于 `1.5 * det_range` 时，盒子沿该方向平移
- `extrinsic_estimation_enable`、`extrinsic_T`、`extrinsic_R`
- `acc_cov`、`gyr_cov`、`b_acc_cov`、`b_gyr_cov`：IMU 噪声与零偏随机游走。`mid360.yaml` 是 `0.1 / 0.1 / 0.0001 / 0.0001`。写进滤波器时，`Q` 的对角顺序是陀螺、加计、陀螺零偏、加计零偏，和 `dfDw` 的列一致

**顶层**

- `feature_extract_enable`：默认 `false`，直接用原始点。打开后按扫描线提取面点
- `point_filter_num`：抽点间隔。`mid360.yaml` 是 3
- `max_iteration`：迭代卡尔曼次数，`mid360.yaml` 为 3（代码缺省值是 4）
- `filter_size_surf`、`filter_size_map`：降采样体素（米），默认 0.5
- `filter_size_corner`：代码会读，缺省 0.5。`mid360.yaml` 里没有这项，读入后不参与降采样
- `cube_side_length`：局部地图立方体边长（米），`mid360.yaml` 为 1000（代码缺省 200）
- `runtime_pos_log_enable`：为 true 时，退出后把耗时写到 `fast_lio/runtime_log/fast_lio_time_log.csv`，并往 `mat_out.txt`、`pos_log.txt` 追加状态。无论是否打开，启动时都会在 `fast_lio/runtime_log/` 下创建 `pos_log.txt`、`mat_pre.txt`、`mat_out.txt`、`dbg.txt`。`mat_pre.txt` 每帧成功更新都会写。`dbg.txt` 只创建、不写入。IMU 初始化完成后还会创建 `imu.txt`，往里面写的语句目前是注释掉的
- `map_file_path`：`/map_save` 的输出路径。`mid360.yaml` 是 `./test.pcd`

**发布**（`publish.*`）

- `scan_publish_enable`：关掉则不发 `/cloud_registered` 和 `/cloud_registered_body`
- `dense_publish_enable`：`false` 时 `/cloud_registered` 和 `/lidar_map` 用降采样后的点。`/cloud_registered_body` 始终是去畸变后的完整点云。`mid360.yaml` 是 false，代码缺省是 true
- `scan_bodyframe_publish_enable`：是否发 `/cloud_registered_body`
- `path_enable`：是否发 `/path`。`mid360.yaml` 默认 true
- `effect_map_enable`：是否发 `/cloud_effected`，默认 false
- `map_enable`：是否每秒累积并发布 `/lidar_map`。`mid360.yaml` 是 true，代码缺省是 false

## 9. 常见问题

**Livox 有数据但程序不吃点云**  
节点只订阅 `sensor_msgs/msg/PointCloud2`。`mid360.yaml` 里的雷达话题是 `/lidar_0/pointcloud`。用 `ros2 topic info /lidar_0/pointcloud -v` 看类型和连接。若驱动发的是 `/livox/lidar`，或类型是 `livox_ros_driver2/msg/CustomMsg`，把 yaml 话题改成驱动实际发布的名字，并把 `xfer_format` 改成 `0`。点字段需要 `intensity tag line timestamp`。

点云订阅使用 `SensorDataQoS`（Best Effort）。发布端若是 Best Effort，订阅端必须同样是 Best Effort；驱动默认的可靠发布可以和这个订阅匹配。对不上时，`ros2 topic info -v` 里双方没有同一条连接。

**找不到字段 `timestamp`**  
MID-360 的点云必须带 `timestamp`。换 `xfer_format: 0` 的驱动或对应的 bag。

**一开始就飞、或转弯就漂**  
先核对：IMU 与雷达是否同步、`extrinsic_T/R` 是否是「雷达在 IMU 系下」的位姿、`imu_topic` 是否提供角速度和线加速度。外参可靠时关闭 `extrinsic_estimation_enable`。播包时确认 `use_sim_time:=true` 且 `ros2 bag play --clock`。

**调用 `/map_save` 后没有文件，或文件是空的**  
服务返回 `Map save disabled.` 时，把 `pcd_save.pcd_save_enable` 设为 true。文件是空的时，先把 `publish.map_enable` 设为 true，跑一段时间再调用服务。路径是 `map_file_path`，相对启动 launch 的当前目录（`mid360.yaml` 里是 `test.pcd`），不在 `fast_lio/pcd/` 下。

**RViz 卡死**  
保持 `publish.path_enable` 为 false，或把 `dense_publish_enable`、`map_enable` 设为 false。`/path` 即使打开也只每 10 帧追加一次，但长轨迹仍会变大。

## 10. 相关工作

- [ikd-Tree](https://github.com/hku-mars/ikd-Tree)：增量 k-d 树
- [IKFoM](https://github.com/hku-mars/IKFoM)：流形上的迭代卡尔曼滤波工具
- [LI-Init](https://github.com/hku-mars/LiDAR_IMU_Init)：雷达-IMU 外参与时间偏移初始化
- [FAST-LIO-LOCALIZATION](https://github.com/HViktorTsoi/FAST_LIO_LOCALIZATION)：在 FAST-LIO 上加重定位
- [FAST-LIVO](https://github.com/hku-mars/FAST-LIVO) / [FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2)：激光-惯性-视觉里程计
- [R2LIVE](https://github.com/hku-mars/r2live)：以 FAST-LIO 为激光-惯性前端
