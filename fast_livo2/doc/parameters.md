# 参数

参数全部来自 yaml。launch 额外传入 `use_sim_time`，并加载 `fast_livo/config/mid360s.yaml` 与 `fast_livo/config/camera_pinhole.yaml`。ROS 2 参数名用 `.` 分隔。各包说明见工程根目录 [README.md](../README.md) 里的包表。

“代码缺省”是 yaml 没写该项时 `declare_parameter` 使用的值。“当前配置”是 `mid360s.yaml` / `camera_pinhole.yaml` 里的值。

## common

| 参数 | 代码缺省 | 当前配置 | 含义 |
| --- | --- | --- | --- |
| `common.lid_topic` | `/livox/lidar` | 同左 | 雷达话题，类型必须是带 `timestamp` 的 `PointCloud2` |
| `common.imu_topic` | `/livox/imu` | 同左 | IMU 话题 |
| `common.img_topic` | `/left_camera/image` | 同左 | 图像话题，类型 `sensor_msgs/Image` |
| `common.img_en` | 1 | 1 | 是否使用图像 |
| `common.lidar_en` | 1 | 1 | 是否使用雷达 |
| `common.ros_driver_bug_fix` | false | false | IMU 时间按与雷达的整数秒差圆整 |

## extrin_calib

| 参数 | 含义 |
| --- | --- |
| `extrinsic_T` | 雷达原点在 IMU 系下的平移，米 |
| `extrinsic_R` | 雷达系到 IMU 系的旋转，3×3 按行展开 |
| `Rcl` | 雷达系到相机系的旋转，按行展开 |
| `Pcl` | 雷达原点在相机系下的平移，米 |

当前配置的 `extrinsic_R` 是单位阵，平移约 `[0.042, 0.023, -0.028]`。`Rcl`、`Pcl` 是示例标定，换设备后必须重标。

## time_offset

| 参数 | 代码缺省 | 当前配置 | 含义 |
| --- | --- | --- | --- |
| `imu_time_offset` | 0 | 0 | 从 IMU 时间戳减去的秒数 |
| `img_time_offset` | 0 | 0.1 | 加到图像时间戳上的秒数 |
| `exposure_time_init` | 0 | 0 | 再加到图像时间上，得到曝光中心 |
| `lidar_time_offset` | 0 | （未写） | 会读入，雷达回调当前未使用 |

## preprocess

| 参数 | 代码缺省 | 当前配置 | 含义 |
| --- | --- | --- | --- |
| `blind` | 0.01 | 0.5 | 盲区半径，米 |
| `point_filter_num` | 3 | 1 | 抽点间隔。1 表示不抽 |
| `filter_size_surf` | 0.5 | 0.1 | LIO 降采样体素，米 |
| `scan_line` | 4 | 4 | 激光通道数。Mid-360S 为 4，驱动把 `line` 写成 0–3 |
| `feature_extract_enabled` | false | （未写） | 打开后按扫描线提取面点。当前默认关闭 |

## imu

| 参数 | 代码缺省 | 当前配置 | 含义 |
| --- | --- | --- | --- |
| `imu_en` | false | true | 是否使用 IMU |
| `imu_int_frame` | 3 | 30 | 初始化累计次数 |
| `acc_cov` | 1.0 | 0.5 | 加计噪声 |
| `gyr_cov` | 1.0 | 0.3 | 陀螺噪声 |
| `gravity_est_en` | true | （未写） | 传播时是否包含重力块 |
| `ba_bg_est_en` | true | （未写） | 传播时是否包含零偏块 |
| `b_acc_cov` / `b_gyr_cov` | — | 0.0001 | **当前代码不读这两项**，零偏随机游走固定为 0.0001 |

## lio

| 参数 | 代码缺省 | 当前配置 | 含义 |
| --- | --- | --- | --- |
| `max_iterations` | 5 | 5 | 迭代卡尔曼次数 |
| `voxel_size` | 0.5 | 0.5 | 根体素边长，米 |
| `max_layer` | 1 | 2 | 八叉树最大层，根为 0 |
| `layer_init_num` | `[5,5,5,5,5]` | 同左 | 各层开始拟合平面的最少点数 |
| `max_points_num` | 50 | 50 | 平面节点保留点数上限 |
| `min_eigen_value` | 0.01 | 0.0025 | 平面判定：最小特征值上限 |
| `dept_err` | 0.05 | 0.02 | 距离噪声，米 |
| `beam_err` | 0.02 | 0.05 | 光束角噪声，度 |
| `sigma_num` | 3 | （未写） | 点到面距离门限倍数 |

注意：代码缺省里 `dept_err` 与 `beam_err` 的数值和当前 yaml 对调了。以 yaml 为准。

## vio

| 参数 | 代码缺省 | 当前配置 | 含义 |
| --- | --- | --- | --- |
| `max_iterations` | 5 | 5 | 每一金字塔层的迭代次数 |
| `patch_size` | 8 | 8 | 图像块边长，像素 |
| `patch_pyrimid_level` | 3 | 4 | 金字塔层数 |
| `img_point_cov` | 100 | 100 | 光度测量方差 |
| `outlier_threshold` | 1000 | 1000 | 取回地图点时的光度误差门限 |
| `normal_en` | true | true | 用平面单应做 warp |
| `raycast_en` | false | false | 空格子沿光线补点 |
| `inverse_composition_en` | false | false | 反向组合更新 |
| `exposure_estimate_en` | true | true | 估计曝光倒数 |
| `inv_expo_cov` | 0.2 | 0.1 | 曝光过程噪声 |
| `grid_size` | 5 | （未写） | 图像格子边长。大于 10 时按它划分；否则用 `grid_n_height` 反推 |
| `grid_n_height` | 17 | （未写） | 图像竖直方向格子数 |

## local_map

| 参数 | 代码缺省 | 当前配置 | 含义 |
| --- | --- | --- | --- |
| `map_sliding_en` | false | false | 是否丢掉远处根体素 |
| `half_map_size` | 100 | 100 | 保留范围，单位是根体素数 |
| `sliding_thresh` | 8 | 8 | 触发滑动的位移，米 |

## uav

| 参数 | 代码缺省 | 当前配置 | 含义 |
| --- | --- | --- | --- |
| `imu_rate_odom` | false | false | 发布高频 IMU 推算里程计 |
| `gravity_align_en` | false | false | 初始化后把重力对齐到世界系 -Z |

## publish

| 参数 | 代码缺省 | 当前配置 | 含义 |
| --- | --- | --- | --- |
| `dense_map_en` | false | true | 彩色/注册点云用完整去畸变点云 |
| `pub_effect_point_en` | false | false | 发布参与匹配的点 |
| `pub_plane_en` | false | false | 发布平面标记 |
| `pub_scan_num` | 1 | 1 | 累计多少段再发一次彩色点云 |
| `blind_rgb_points` | 0.01 | 0.0 | 相机系距离小于该值的点不着色 |

## pcd_save / image_save / evo

| 参数 | 代码缺省 | 当前配置 | 含义 |
| --- | --- | --- | --- |
| `pcd_save.pcd_save_en` | false | false | 是否存点云 |
| `pcd_save.type` | 0 | 0 | 0 世界系，1 IMU 机体系 |
| `pcd_save.interval` | -1 | -1 | 小于 0 表示退出时一次性写盘 |
| `pcd_save.filter_size_pcd` | 0.5 | 0.15 | 退出时 RGB 地图的降采样体素 |
| `pcd_save.colmap_output_en` | false | false | 写 COLMAP 文本和去畸变图像 |
| `image_save.img_save_en` | false | false | 是否存 VIO 图像 |
| `image_save.interval` | 1 | 1 | 每隔多少帧 VIO 存一张 |
| `evo.pose_output_en` | false | false | 是否写 TUM 风格轨迹 |
| `evo.seq_name` | `01` | `mid360s` | 轨迹文件名 |

## camera_pinhole.yaml

这些参数没有 `common.` 前缀，和 mapping 参数一起装进同一节点。

| 参数 | 当前配置 | 含义 |
| --- | --- | --- |
| `cam_model` | `Pinhole` | 也支持 `Ocam`、`EquidistantCamera`、`PolynomialCamera`、`ATAN` |
| `cam_width` / `cam_height` | 1280 / 1024 | 原始分辨率 |
| `scale` | 0.5 | 处理分辨率相对原始分辨率的比例 |
| `cam_fx` `cam_fy` `cam_cx` `cam_cy` | 见文件 | 原始分辨率下的针孔内参 |
| `cam_d0` … `cam_d3` | 见文件 | 径向和切向畸变 |

`VioManager::processFrame` 若发现图像尺寸与相机模型不一致，会按模型宽高缩放。launch 若打开 `republish`，节点收到的是转发后的原图。

## debug

| 参数 | 代码缺省 | 含义 |
| --- | --- | --- |
| `debug.plot_time` | -10 | 接近该时刻（相对第一帧）时打开视觉调试画图 |
| `debug.frame_cnt` | 6 | 与 `plot_time` 一起决定调试窗口宽度 |

当前 yaml 未写这两项，默认不会进入调试画图。
