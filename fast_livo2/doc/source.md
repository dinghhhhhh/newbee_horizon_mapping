# 源码结构

`fast_livo2/` 是工程目录，里面有六个 ROS 2 包。节点包名仍是 `fast_livo`。估计分别在 `livo_imu`、`livo_voxel_map`、`livo_vio`。

怎么编译和启动见 [../README.md](../README.md)。算法见 [algorithm.md](algorithm.md)，一帧怎么切见 [dataflow.md](dataflow.md)。各包接口见：

- [livo_common](../livo_common/README.md)
- [livo_preprocess](../livo_preprocess/README.md)
- [livo_imu](../livo_imu/README.md)
- [livo_voxel_map](../livo_voxel_map/README.md)
- [livo_vio](../livo_vio/README.md)
- [fast_livo](../fast_livo/README.md)

## 包

| 包 | 角色 | 依赖 |
| --- | --- | --- |
| `livo_common` | `FilterState`、测量包、`CovariancePoint`、日志宏 | `utils`、`vikit_common` |
| `livo_preprocess` | Mid-360S `PointCloud2` 解析与特征提取 | `livo_common` |
| `livo_imu` | IMU 初始化、预测、去畸变 | `livo_common` |
| `livo_voxel_map` | 体素八叉树、平面拟合、LIO 更新 | `livo_common` |
| `livo_vio` | 直接法视觉前端 | `livo_common`、`livo_voxel_map`、`vikit_common` |
| `fast_livo` | `LivMappingNode`、launch、config、RViz | 上面全部 |

依赖是单向的：公共类型 → 预处理 / IMU / 体素地图 → 视觉 → 节点。LIO 和 VIO 仍在同一进程里改同一份 `FilterState`。

## 目录

```
fast_livo2/
  livo_common/include/livo_common/
    filter_state.h          19 维名义状态与协方差
    measurement.h           模式、单次更新测量、切段后的扫描测量
    covariance_point.h      带协方差的地图点
    ros_compat.h            日志宏
  livo_preprocess/
    include/livo_preprocess/mid360s_preprocessor.h
    src/mid360s_preprocessor.cpp
    src/mid360s_feature.cpp
  livo_imu/
    include/livo_imu/imu_propagator.h
    src/imu_propagator.cpp
  livo_voxel_map/
    include/livo_voxel_map/voxel_map.h
    src/voxel_map.cpp
    src/voxel_octree.cpp
    src/voxel_map_viz.cpp
  livo_vio/
    include/livo_vio/
      vio_manager.h
      camera_frame.h
      visual_map_point.h
      patch_observation.h
    src/vio_manager.cpp
    src/vio_patch.cpp
    src/vio_photometric_update.cpp
    src/vio_debug.cpp
    src/camera_frame.cpp
    src/visual_map_point.cpp
  fast_livo/
    include/fast_livo/
      liv_mapping_node.h
      camera_loader.h
    src/main.cpp
    src/liv_mapping_node.cpp
    src/liv_sync.cpp
    src/liv_publish.cpp
    config/ launch/ rviz_cfg/ scripts/
  cmake/livo_build.cmake    各包共用的编译选项和 ROOT_DIR
  runtime_log/              运行时创建，写调试记录、可选地图和轨迹
  doc/
```

公共类型和 SO(3) 运算来自工作空间里的 `utils`：`Pose6D`、`set_pose6d`、`exp_so3`、`G_m_s2`。

## 类

| 类 | 职责 |
| --- | --- |
| `LivMappingNode` | ROS 接口、缓冲、同步、调用下面三个模块、发布 |
| `Mid360sPreprocessor` | `PointCloud2` → 带时间的点云。默认不提特征 |
| `ImuPropagator` | 静止初始化、EKF 预测、LIO 去畸变 |
| `VoxelMapManager` | 体素地图、点到面匹配、LIO 迭代更新 |
| `VoxelOctoTree` | 单个根体素下的八叉树和平面 |
| `VioManager` | 视觉地图、图像块 warp、光度迭代更新 |
| `CameraFrame` | 一帧灰度图和 `T_f_w`（世界 → 相机） |
| `VisualMapPoint` | 视觉地图点及其观测 |
| `PatchObservation` | 某点在某帧上的图像块、像素和拍摄位姿 |
| `FilterState` | 19 维名义状态、协方差、boxplus / boxminus |

## 调用关系

```text
main
 └─ LivMappingNode::run
      ├─ lidarPclCbk / imuCbk / imgCbk     写入缓冲
      ├─ syncPackages                      得到 ScanMeasurement
      ├─ processImu
      │    └─ ImuPropagator::process
      │         ├─ imuInit                 初始化阶段
      │         └─ undistortPcl            预测 + 可选去畸变
      └─ stateEstimationAndMapping
           ├─ handleLio
           │    ├─ VoxelMapManager::buildVoxelMap      仅首帧
           │    ├─ VoxelMapManager::stateEstimation
           │    └─ VoxelMapManager::updateVoxelMap
           └─ handleVio
                └─ VioManager::processFrame
                     ├─ retrieveFromVisualSparseMap
                     ├─ computeJacobianAndUpdateEkf
                     ├─ generateVisualMapPoints
                     ├─ updateVisualMapPoints
                     └─ updateReferencePatch
```

`VioManager` 持有指向 `LivMappingNode::state_` 和 `state_propagat_` 的指针，视觉更新直接改同一份状态。`VoxelMapManager` 持有状态副本，`handleLio` 在更新后再拷回 `state_`。

## 坐标系

| 名字 | 含义 |
| --- | --- |
| 世界系 `camera_init` | IMU 初始化（及可选重力对齐）后的固定系 |
| IMU 系 | 状态里的 `rot_end`、`pos_end` 描述的机体 |
| 雷达系 | 点云原始坐标。到 IMU：`p_I = extrinsic_R p_L + extrinsic_T` |
| 相机系 | `p_c = Rcl p_L + Pcl`。`CameraFrame::T_f_w_` 是世界到相机 |

发布的里程计和点云都在 `camera_init`。机体系点云只在 `pcd_save.type = 1` 存盘时用到，坐标是 IMU 系。

## 点的时间字段

输入点云是 Livox Mid-360S 的 `sensor_msgs/PointCloud2`，字段为 `x y z intensity tag line timestamp`。`timestamp` 是绝对时间（纳秒）。预处理把它相对消息头换成毫秒，写入内部点的 `curvature`。LIVO 切段后 `curvature` 改成相对上次更新时刻。去畸变使用 `curvature / 1000` 作为秒。
