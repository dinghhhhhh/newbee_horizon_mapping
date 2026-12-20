# FAST-LIVO2 中文说明（ROS 2 分支）

FAST-LIVO2（Fast, Direct LiDAR-Inertial-Visual Odometry）是香港大学 MaRS 实验室的激光-惯性-视觉里程计。它用同一套误差状态迭代卡尔曼滤波，把 IMU 预测、体素平面地图上的点到面约束，以及图像块光度误差紧耦合在一起。激光提供几何和尺度，IMU 提供短时运动，相机在几何退化时补上纹理约束。

本文档对应当前仓库里的 ROS 2 源码。论文：

- [FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry](https://arxiv.org/pdf/2408.14035)
- [FAST-LIVO2 on Resource-Constrained Platforms](https://arxiv.org/pdf/2501.13876)
- [FAST-LIVO: Fast and Tightly-coupled Sparse-Direct LiDAR-Inertial-Visual Odometry](https://arxiv.org/pdf/2203.00893)

算法细节、一帧数据怎么走、源码文件和完整参数表分别在：

| 文档 | 内容 |
| --- | --- |
| [doc/algorithm.md](doc/algorithm.md) | 状态、IMU 预测、体素地图 LIO、直接法 VIO |
| [doc/dataflow.md](doc/dataflow.md) | 三种运行模式、时间同步、LIO/VIO 切帧 |
| [doc/source.md](doc/source.md) | 目录、类和调用关系 |
| [doc/parameters.md](doc/parameters.md) | yaml 参数与代码缺省值 |

可执行文件是 `fast_livo_mapping`。节点名 `fastLivoMapping`。配置是 `fast_livo/config/mid360s.yaml` 和 `fast_livo/config/camera_pinhole.yaml`。

`fast_livo2/` 是工程目录，里面有六个 ROS 2 包。各包的接口、文件和算法入口见对应 README：

| 包 | 角色 | 说明 |
| --- | --- | --- |
| `livo_common` | 滤波状态、测量包、带协方差的地图点 | [livo_common/README.md](livo_common/README.md) |
| `livo_preprocess` | Mid-360S 预处理入口，实现在工作空间的 `livox_preprocess` | [livo_preprocess/README.md](livo_preprocess/README.md) |
| `livo_imu` | IMU 初始化、预测、去畸变 | [livo_imu/README.md](livo_imu/README.md) |
| `livo_voxel_map` | 体素平面地图与 LIO 更新 | [livo_voxel_map/README.md](livo_voxel_map/README.md) |
| `livo_vio` | 直接法视觉前端 | [livo_vio/README.md](livo_vio/README.md) |
| `fast_livo` | 节点、launch、配置和 RViz | [fast_livo/README.md](fast_livo/README.md) |

依赖是单向的：`livo_common` → 预处理 / IMU / 体素地图 → 视觉 → 节点。LIO 和 VIO 仍在同一进程里改同一份 `FilterState`。

## 1. 环境

| 依赖 | 版本 / 说明 |
| --- | --- |
| Ubuntu | 24.04 |
| ROS 2 | Jazzy。`CMakeLists.txt` 在其他发行版上直接失败 |
| PCL | >= 1.8 |
| Eigen | >= 3.3.4 |
| OpenCV | >= 4.2 |
| Sophus | Jazzy 自带模板头文件 |
| `vikit_common` | 本工作空间自带，相机模型从节点参数加载 |
| `utils` | 本工作空间公共数学库 |
| `livo_common` 等 | `fast_livo2` 下的六个算法 / 节点包，见上表 |
| Livox 驱动 | 运行时需要。本包只订阅标准 `sensor_msgs/PointCloud2`，编译不再依赖 `livox_ros_driver2` |

本包只支持 Livox Mid-360S。驱动必须发布 `sensor_msgs/msg/PointCloud2`，对应 `xfer_format:=0`。点字段需要 `x y z intensity tag line timestamp`。`timestamp` 是绝对时间（纳秒），预处理后相对消息头换成毫秒，写入 `curvature`。

## 2. 编译

```bash
source /opt/ros/jazzy/setup.bash
cd /path/to/newbee_horizon_mapping
colcon build --packages-up-to fast_livo
source install/setup.bash
```

`ROOT_DIR` 在编译时写成 **fast_livo2 工程根目录**。运行时会创建 `fast_livo2/runtime_log/` 并写入调试记录，不随 install 空间走。

## 3. 启动

先 source 本工作空间。实机还要单独启动 Livox 驱动，并把 `xfer_format` 设为 `0`，这样点云才是带 `timestamp` 的 `PointCloud2`。

实机：

```bash
# 终端 1：驱动发布 PointCloud2
ros2 launch livox_ros_driver2 rviz_MID360_launch.py
# 终端 2
ros2 launch fast_livo mapping_mid360s.launch.py
```

播 bag：

```bash
ros2 launch fast_livo mapping_mid360s.launch.py use_sim_time:=true
ros2 bag play 你的bag目录 --clock
```

| launch 参数 | 默认 | 作用 |
| --- | --- | --- |
| `use_sim_time` | `false` | 为 true 时使用 `/clock`。播 bag 时打开 |
| `rviz` | `true` | 是否启动 RViz2 |
| `republish` | `true` | 把 `/left_camera/image/compressed` 转成 `/left_camera/image` |

节点订阅的图像话题是 yaml 里的 `common.img_topic`，默认 `/left_camera/image`，类型 `sensor_msgs/Image`。相机若只发 compressed，保持 `republish:=true`。

关掉 RViz 或图像转发：

```bash
ros2 launch fast_livo mapping_mid360s.launch.py rviz:=false republish:=false
```

## 4. 传感器与时间

默认话题：

| 传感器 | 话题 | 类型 |
| --- | --- | --- |
| Mid-360S | `/livox/lidar` | `sensor_msgs/msg/PointCloud2` |
| IMU | `/livox/imu` | `sensor_msgs/msg/Imu` |
| 相机 | `/left_camera/image` | `sensor_msgs/msg/Image` |

IMU 和雷达必须时间同步。图像时间会加上 `time_offset.img_time_offset`（`mid360s.yaml` 为 0.1 秒），再加 `exposure_time_init` 得到曝光中心，LIVO 模式按这个时刻切开雷达扫描。

`time_offset.imu_time_offset` 从每个 IMU 时间戳里减去。`lidar_time_offset` 会被读入，当前雷达回调没有使用。

没有硬件同步、且驱动时间戳差一整秒时，可把 `common.ros_driver_bug_fix` 设为 `true`，IMU 时间会按与最近雷达时间的整数秒差圆整。

## 5. 外参与相机

外参有两组，都写在 `fast_livo/config/mid360s.yaml` 的 `extrin_calib`：

- `extrinsic_T` / `extrinsic_R`：**雷达在 IMU 坐标系下的位姿**。平移单位米，旋转是 3×3 矩阵按行展开。当前示例旋转是单位阵。
- `Rcl` / `Pcl`：把雷达系点变到相机系，`p_c = Rcl p_l + Pcl`。

相机内参在 `fast_livo/config/camera_pinhole.yaml`。`cam_width` / `cam_height` 是原始分辨率，`scale: 0.5` 表示处理前把图像缩到一半，内参按原始分辨率填写。畸变系数是 `cam_d0`…`cam_d3`。

标定可用 [FAST-Calib](https://github.com/hku-mars/FAST-Calib)，输出可直接填进 yaml。手持同步方案见 [LIV_handhold](https://github.com/xuankuzcr/LIV_handhold)。

启动后前 `imu.imu_int_frame` 次（默认 30）只做 IMU 静止初始化，不去畸变、不建图。初始化期间机体应保持静止。`uav.gravity_align_en` 为 true 时，初始化结束后把重力转到世界系 `(0, 0, -1)`。

## 6. 输出

话题名在代码里写死。

| 话题 | 类型 | 何时发布 |
| --- | --- | --- |
| `/aft_mapped_to_init` | `nav_msgs/msg/Odometry` | 每次 LIO 更新。`frame_id=camera_init`，`child_frame_id=aft_mapped` |
| `/path` | `nav_msgs/msg/Path` | 每次 LIO 更新追加一个位姿 |
| `/cloud_registered` | `sensor_msgs/msg/PointCloud2` | LIVO 模式在 VIO 之后发彩色点云；ONLY_LIO / ONLY_LO 发世界系强度点云。`frame_id=camera_init` |
| `/rgb_img` | `sensor_msgs/msg/Image` | VIO 之后，带跟踪点标记的图像 |
| `/cloud_effected` | `sensor_msgs/msg/PointCloud2` | `publish.pub_effect_point_en` 为 true 时，参与匹配的点 |
| `/planes` | `visualization_msgs/msg/MarkerArray` | `publish.pub_plane_en` 为 true 时发布平面 |
| `/LIVO2/imu_propagate` | `nav_msgs/msg/Odometry` | `uav.imu_rate_odom` 为 true 时，约 250 Hz 的 IMU 推算位姿 |
| `/mavros/vision_pose/pose` | `geometry_msgs/msg/PoseStamped` | 每次 LIO 更新 |
| TF `camera_init` → `aft_mapped` | — | 与里程计同一时刻 |

`camera_init` 是初始 IMU 世界系。`dense_map_en` 为 true 时，着色用去畸变后的完整点云；为 false 时用降采样点云。`publish.pub_scan_num` 控制累计多少段再发一次彩色点云。

## 7. 保存地图和轨迹

`pcd_save.pcd_save_en` 为 true 时，退出或按间隔把点云写到 `fast_livo2/runtime_log/pcd/`。

| `pcd_save.type` | 内容 |
| --- | --- |
| 0 | 世界系。开了图像则存 RGB，否则存强度 |
| 1 | IMU 机体系强度点云 |

`interval < 0` 时在退出时写 `all_raw_points.pcd`，开了图像还会再写降采样后的 `all_downsampled_points.pcd`。`interval > 0` 时每累计这么多次 LIO 写一个以时间戳命名的 pcd。

`colmap_output_en` 为 true 时，额外写 COLMAP 文本：`runtime_log/Colmap/sparse/0/` 下的 `cameras.txt`、`images.txt`、`points3D.txt`，图像在 `runtime_log/Colmap/images/`。

`image_save.img_save_en` 为 true 时，按 `interval` 把 VIO 图像存到 `runtime_log/image/`，位姿写入 `image_poses.txt`。

`evo.pose_output_en` 为 true 时，LIO 位姿追加到 `runtime_log/result/<seq_name>.txt`，格式为 `t x y z qx qy qz qw`。

无论是否打开上述开关，启动时都会创建 `runtime_log/mat_pre.txt` 和 `runtime_log/mat_out.txt`，分别记录更新前、更新后的姿态、位置、速度、零偏和曝光倒数。

## 8. 常用参数

完整表见 [doc/parameters.md](doc/parameters.md)。下面是复现时最常改的几项。

**模式**

- `common.img_en`、`common.lidar_en`、`imu.imu_en`：三者都开是 LIVO；关图像、开 IMU 是 ONLY_LIO；再关 IMU 是 ONLY_LO。

**预处理**

- `preprocess.blind`：盲区半径（米），`mid360s.yaml` 为 0.5
- `preprocess.point_filter_num`：抽点间隔，默认配置是 1（不抽）
- `preprocess.filter_size_surf`：LIO 降采样体素，默认 0.1 m
- `preprocess.scan_line`：激光通道数，Mid-360S 为 4

**IMU**

- `imu.imu_int_frame`：初始化累计的处理次数，默认配置 30
- `imu.acc_cov`、`imu.gyr_cov`：默认配置 0.5、0.3
- yaml 里的 `imu.b_acc_cov`、`imu.b_gyr_cov` 当前没有读入，代码把零偏随机游走固定为 `0.0001`

**LIO 地图**

- `lio.voxel_size`：根体素边长，默认 0.5 m
- `lio.max_layer`：八叉树层数，默认 2
- `lio.min_eigen_value`：平面判定阈值，默认 0.0025
- `lio.max_iterations`：迭代次数，默认 5

**VIO**

- `vio.patch_size`：图像块边长，默认 8
- `vio.patch_pyrimid_level`：金字塔层数，默认 4
- `vio.img_point_cov`：光度测量方差，默认 100
- `vio.exposure_estimate_en`：是否估计曝光倒数

## 9. 常见问题

**节点收不到点云**  
确认驱动发的是 `sensor_msgs/msg/PointCloud2`，话题与 `common.lid_topic` 一致。用 `ros2 topic info /livox/lidar -v` 看类型。`xfer_format` 需要是 `0`。点字段需要 `intensity tag line timestamp`。若驱动仍发 `CustomMsg`，把 `xfer_format` 改成 `0` 后重新启动驱动。

**一直停在 IMU Initializing**  
初始化要累计约 30 次同步成功的测量。开头保持静止。若雷达或 IMU 没有数据，同步函数会一直返回失败。

**图像话题没有数据**  
默认 launch 会把 compressed 转到 `/left_camera/image`。相机话题不同时，改 yaml 的 `common.img_topic`，或改 launch 里的 remapping。图像尺寸必须能被 `camera_pinhole.yaml` 的宽高和 `scale` 对上。

**一开始就飞**  
先核对：IMU 与雷达是否同步、`extrinsic_T/R` 是否是「雷达在 IMU 系下」、`Rcl/Pcl` 是否是雷达到相机、初始化期间是否静止。播包时确认 `use_sim_time:=true` 且 `ros2 bag play --clock`。

**LIVO 模式下 `/cloud_registered` 很稀**  
彩色点云在 VIO 之后发布，并且只保留投影进当前图像、且距离大于 `blind_rgb_points` 的点。`pub_scan_num` 大于 1 时会再攒几段才发。

**RViz 卡顿**  
把 `publish.dense_map_en`、`publish.pub_plane_en` 设为 false。`/path` 每次 LIO 都会追加，长轨迹会变大。

## 10. 许可与引用

源码按 [GPLv2](http://www.gnu.org/licenses/) 发布。商业使用请联系原作者 Chunran Zheng（zhengcr@connect.hku.hk）和 Fu Zhang 教授（fuzhang@hku.hk）。

相关资源：

- 原仓库：[hku-mars/FAST-LIVO2](https://github.com/hku-mars/FAST-LIVO2)
- 数据集：见原仓库说明，或 [Global-LVBA](https://github.com/xuankuzcr/Global-LVBA)
- 演示视频：[Bilibili](https://www.bilibili.com/video/BV1Ezxge7EEi)、[YouTube](https://youtu.be/6dF2DzgbtlY)
