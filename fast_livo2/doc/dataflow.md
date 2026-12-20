# 数据流与同步

主循环在 `LivMappingNode::run`：`spin_some` 收消息，`syncPackages` 组一包，`processImu` 做预测和去畸变，再按 `lio_vio_flg` 进入 LIO 或 VIO。同步失败则休眠，这一拍不更新。

算法公式见 [algorithm.md](algorithm.md)。

## 1. 三种模式

启动时由开关决定，运行中不改：

```text
img_en && lidar_en  →  LIVO
否则 imu_en         →  ONLY_LIO
否则                →  ONLY_LO
```

| 模式 | 输入 | 一帧怎么更新 |
| --- | --- | --- |
| LIVO | 雷达 + IMU + 图像 | 图像时刻切开扫描，先 LIO 再 VIO，交替进行 |
| ONLY_LIO | 雷达 + IMU | 等一整帧雷达和覆盖到帧末的 IMU，做一次 LIO |
| ONLY_LO | 仅雷达 | 不传播 IMU，`lio_vio_flg = LO`，仍走 `handleLio` |

`ONLY_LO` 需要同时关掉 `imu.imu_en`。此时 `ImuPropagator::disableImu` 生效，去畸变改走匀速模型。

## 2. 回调里做什么

**雷达** `lidarPclCbk`：订阅 `sensor_msgs/PointCloud2`。时间回退则清空缓冲；`Mid360sPreprocessor` 把 `timestamp` 换成相对帧起点的毫秒后写入 `curvature`，再入队。

**IMU** `imuCbk`：第一帧雷达到来之前丢弃。时间戳减去 `imu_time_offset`。回退则丢弃该条。`uav.imu_rate_odom` 打开时，另存一份给高频推算。

**图像** `imgCbk`：时间戳加上 `img_time_offset`。与上一帧间隔小于 0.02 秒则丢弃。转成 BGR 后入队。曝光中心在同步时再加 `exposure_time_init`。

## 3. ONLY_LIO 同步

1. 取出队首雷达，帧末时间 = 帧头 + 最后一个点的 `curvature/1000`。
2. 等到最新 IMU 时间不早于帧末。
3. 弹出所有时间不超过帧末的 IMU，组成一包，`lio_vio_flg = LIO`，`lio_time` 为帧末。

`pcl_proc_cur` 就是这一帧雷达。点的时间原点仍是帧起点。连续扫描时，上一帧末与本帧起点接近，和 IMU 传播的 `offset_time` 对齐。

## 4. LIVO 同步

LIVO 用 `last_lio_update_time` 和上一拍的 `lio_vio_flg` 决定这一拍做 LIO 还是 VIO。

### 4.1 上一拍是 WAIT 或 VIO → 这一拍做 LIO

图像时刻 `t_img = img_time + exposure_time_init`。需要最新雷达和 IMU 都盖过 `t_img`。

- 弹出时间在 `(last_lio_update_time, t_img]` 内的 IMU。
- 把上一拍留下的 `pcl_proc_next` 拷到 `pcl_proc_cur`。
- 继续吃雷达缓冲里帧头不晚于 `t_img` 的扫描。每个点：
  - 相对该帧起点的时间早于 `t_img`：`curvature` 改成相对 `last_lio_update_time`，放入 `pcl_proc_cur`
  - 否则：`curvature` 改成相对 `t_img`，放入 `pcl_proc_next`
- `lio_time = t_img`，`lio_vio_flg = LIO`

因此这一段 LIO 的扫描结束时刻是图像时刻，不一定是雷达帧末。

### 4.2 上一拍是 LIO → 这一拍做 VIO

弹出队首图像，`vio_time = t_img`，`lio_vio_flg = VIO`。这一包不再附带 IMU；IMU 已在上一拍 LIO 用到 `t_img`。`processImu` 仍会再传播一次，把状态推到 `vio_time`。若 LIO 已经积到同一时刻，间隔接近 0。

VIO 不去畸变点云，也不更新体素地图。它使用上一拍 LIO 留下的 `pv_list_`。

## 5. 一拍内部

```text
syncPackages
    │
    ├─ processImu
    │     ImuPropagator::process
    │     可选 gravityAlignment
    │     state_propagat_ ← state_
    │
    └─ stateEstimationAndMapping
          ├─ LIO / LO → handleLio
          │     降采样
          │     首帧先 buildVoxelMap
          │     stateEstimation
          │     刷新点协方差，updateVoxelMap
          │     可选 mapSliding
          │     发布里程计、路径、点云
          │
          └─ VIO → handleVio
                processFrame（取点、光度更新、补点）
                发布彩色点云和 /rgb_img
```

IMU 仍在初始化时，`feats_undistort_` 为空，`handleLio` 直接返回。VIO 若 `pcl_w_wait_pub_` 为空也返回，因此系统要先成功跑过至少一帧 LIO。

## 6. 时间原点小结

| 量 | ONLY_LIO | LIVO 切段之后 |
| --- | --- | --- |
| 点的 `curvature` | 相对该雷达帧起点，毫秒 | 相对 `last_lio_update_time` 或本次 `lio_time` |
| `Pose6D.offset_time` | 相对 `last_prop_end_time_` | 同样相对上次传播结束时刻 |
| LIO 更新时刻 | 雷达帧末 | 图像曝光中心 |
| VIO 更新时刻 | — | 同一图像曝光中心 |

去畸变比较的是 `curvature/1000` 和 `offset_time`，两者必须在同一原点上。LIVO 切点代码就是为了对齐这两个原点。

## 7. 高频 IMU 推算

`uav.imu_rate_odom` 为 true 时，4 ms 定时器 `imuPropCallback` 从最近一次 EKF 更新的状态出发，用之后的 IMU 把位姿推到最新 IMU 时刻，发布 `/LIVO2/imu_propagate`。这是开环积分，不替代 LIO/VIO 更新。默认配置关闭。
