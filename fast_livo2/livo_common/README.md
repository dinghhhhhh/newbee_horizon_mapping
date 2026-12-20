# livo_common

FAST-LIVO2 的公共类型包。没有可执行文件，也没有 `.cpp`，只导出头文件接口库。其他五个包都依赖它。

工程总说明见 [../README.md](../README.md)。状态定义和算法见 [../doc/algorithm.md](../doc/algorithm.md)。

## 职责

把滤波状态、一次测量、带协方差的地图点，以及日志宏集中在一处，避免 IMU、体素地图、视觉前端各自再定义一份。

| 头文件 | 内容 |
| --- | --- |
| `include/livo_common/filter_state.h` | `FilterState`：19 维名义状态与协方差，以及 boxplus / boxminus |
| `include/livo_common/measurement.h` | `SlamMode`、`EkfState`、`UpdateMeasurement`、`ScanMeasurement` |
| `include/livo_common/covariance_point.h` | `CovariancePoint`：雷达系 / IMU 系 / 世界系坐标和点协方差 |
| `include/livo_common/ros_compat.h` | `ROS_INFO` 等宏接到 `rclcpp` |

公共数学（`exp_so3`、`Pose6D`、`G_m_s2`）来自工作空间里的 `utils`。点云类型 `PointCloudXYZI` 也从那里引入。

## 状态

误差状态 19 维，排列如下：

| 下标 | 分量 | 含义 |
| --- | --- | --- |
| 0:3 | 姿态 | IMU 姿态，世界系 ← IMU 系。更新时右乘 `Exp(δθ)` |
| 3:6 | 位置 | IMU 位置，世界系 |
| 6 | 曝光倒数 | 光度残差里乘到当前图像灰度上 |
| 7:10 | 速度 | IMU 速度，世界系 |
| 10:13 | 陀螺零偏 | |
| 13:16 | 加计零偏 | |
| 16:19 | 重力 | 世界系，初始化后模长约 9.81 |

`operator+` 把误差加到名义状态上。`operator-` 得到两个名义状态之差，姿态取 `Log(R_b^T R_a)`。

## 测量

`SlamMode` 在启动时由 `img_en` / `lidar_en` / `imu_en` 选定：

- `LIVO`：雷达 + IMU + 图像，按图像时刻切开扫描
- `ONLY_LIO`：雷达 + IMU，整帧一次更新
- `ONLY_LO`：只有雷达

`ScanMeasurement` 保存一帧（或切段后的）雷达，以及若干次 `UpdateMeasurement`。LIO 带 IMU 队列；VIO 带图像。`last_lio_update_time` 是上一次传播结束时刻，切点后的 `curvature` 相对它计算。

## 地图点

`CovariancePoint` 同时保存：

- `point_b`：雷达机体系
- `point_i`：IMU 机体系
- `point_w`：世界系
- `body_var`：雷达系测量噪声（距离 + 光束角）
- `var`：世界系点协方差，含姿态和位置不确定度
- `normal`：所在平面法向，视觉建点时写入

LIO 匹配、体素平面拟合和视觉地图点都用这个结构。

## 依赖

`utils`、`vikit_common`、`rclcpp`、`sensor_msgs`、Eigen、PCL、OpenCV、Sophus。

## 编译

本包随 `fast_livo` 一起编：

```bash
colcon build --packages-up-to fast_livo
```

单独编：

```bash
colcon build --packages-up-to livo_common
```
