# livo_imu

IMU 静止初始化、误差状态前向传播，以及激光点云运动去畸变。

工程总说明见 [../README.md](../README.md)。预测公式见 [../doc/algorithm.md](../doc/algorithm.md)。

## 职责

`LivMappingNode::processImu` 调用 `ImuPropagator::process`。本包同时完成 EKF 预测：按 IMU 间隔推进 `FilterState` 的名义状态和 19 维协方差。

- LIO 段：传播到扫描（或切段）结束时刻，并把点补偿到该时刻的雷达系
- VIO 段：只传播到图像时刻，不去畸变点云
- 关掉 IMU 时走 `forwardWithoutImu`：匀速模型推进位姿，再用常角速度把点补到帧末

## 文件

| 文件 | 内容 |
| --- | --- |
| `include/livo_imu/imu_propagator.h` | `ImuPropagator` 声明、外参和噪声接口 |
| `src/imu_propagator.cpp` | `imuInit`、`undistortPcl`、`forwardWithoutImu`、`process` |

## 初始化

假定开头机体静止。累计 `imu.imu_int_frame` 次（默认配置 30）处理成功的测量后结束。

- 加速度均值的反方向作为重力，模长固定为 `G_m_s2`
- 用静止段加速度均值的模，把后续原始加速度缩放到 m/s²
- 陀螺零偏写成 0，留给后续滤波估计
- 姿态保持单位阵。`uav.gravity_align_en` 打开时，重力对齐在 `LivMappingNode::gravityAlignment` 里另做

初始化期间 `process` 只调用 `imuInit`，输出点云为空。机体应保持静止。

## 前向传播

每个 IMU 间隔：

1. 相邻两条 IMU 的角速度、加速度取平均，减去零偏。加速度先按静止均值缩放。
2. 离散误差状态转移 `F_x`。下标：0 姿态，3 位置，6 曝光，7 速度，10 陀螺零偏，13 加计零偏，16 重力。
3. 过程噪声 `Q`：陀螺、加计、零偏随机游走；打开曝光估计时再给曝光倒数加噪声。
4. 协方差：`P ← F_x P F_x^T + Q`。
5. 名义状态：姿态右乘 `Exp(ω dt)`，加速度转到世界系后加上重力，再积分速度和位置。

每个间隔末尾把位姿记入 `imu_pose_`，`offset_time` 相对 `last_prop_end_time_`。LIVO 切点后，点的 `curvature` 也相对同一时刻。

第一段可能跨过上次传播结束时刻；最后一段截到 `prop_end_time`。

## 去畸变

LIO 段在 IMU 传播完成后，调用工作空间里的 `lidar_undistort`。输入是本段记下的 `Pose6D` 序列、雷达–IMU 外参，以及帧末 IMU 位姿。FAST-LIVO 把间隔角速度和加速度写在 `Pose6D` 的区间起点。

从帧末往回走。点在时刻 i 的雷达系：

1. 乘外参到 IMU 系
2. 乘当时姿态到世界系
3. 减去帧末 IMU 位置，转回帧末姿态
4. 再变回雷达系

`ext_r_ri = R_L^I^T R_end^T`、`exr_r_ext_t = R_L^I^T t_L^I` 预先乘好，避免每个点重复算。

## 主要接口

| 函数 | 作用 |
| --- | --- |
| `setExtrinsic` | 雷达在 IMU 系下的平移和旋转，对应 yaml 的 `extrinsic_T` / `extrinsic_R` |
| `setGyrCovScale` / `setAccCovScale` | 测量噪声，对应 `imu.gyr_cov` / `imu.acc_cov` |
| `setGyrBiasCov` / `setAccBiasCov` | 零偏随机游走。当前节点固定写成 `0.0001`，yaml 的 `b_gyr_cov` / `b_acc_cov` 没有读入 |
| `setImuInitFrameNum` | 初始化累计次数 |
| `disableImu` / `disableGravityEst` / `disableBiasEst` / `disableExposureEst` | 关掉对应估计 |
| `process` | 初始化或传播 + 可选去畸变 |

## 依赖

`livo_common`、`nav_msgs`、`sensor_msgs`、PCL、Eigen。
