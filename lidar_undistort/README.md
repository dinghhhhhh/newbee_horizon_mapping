# lidar_undistort

按 IMU 传播得到的 `Pose6D` 轨迹，把一帧雷达点补偿到扫描结束时刻的雷达系。不碰滤波器。

FAST-LIO2 和 FAST-LIVO2 在完成各自的 IMU 预测后调用同一函数。

## 接口

```cpp
undistortToScanEnd(cloud, imu_pose, lidar_r_wrt_imu, lidar_t_wrt_imu,
                   rot_end, pos_end, rate_source);
```

- `cloud`：雷达系点，`curvature` 是相对轨迹时间原点的毫秒，原地改写
- `imu_pose`：每个 IMU 间隔末尾的位姿
- `rot_end` / `pos_end`：扫描结束时刻 IMU 在世界系下的姿态和位置
- `rate_source`：区间内角速度、加速度取起点还是终点。FAST-LIO 用 `IntervalTail`，FAST-LIVO 用 `IntervalHead`

补偿公式：

```text
p_I = R_L^I p_L + t_L^I
p_W = R_i p_I + t_i
p_L_end = R_L^Iᵀ ( R_endᵀ (p_W - p_end) - t_L^I )
```

## 依赖

`utils`、PCL、Eigen。
