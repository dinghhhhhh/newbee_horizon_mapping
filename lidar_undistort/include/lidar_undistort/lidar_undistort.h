#ifndef LIDAR_UNDISTORT_H_
#define LIDAR_UNDISTORT_H_

#include <utils/geometry.h>
#include <utils/macros.h>
#include <utils/so3_math.h>
#include <utils/types.h>

#include <vector>

// 去畸变时，区间内角速度 / 加速度取 Pose6D 的哪一端。
// FAST-LIO 把该间隔的平均量写在区间末端；FAST-LIVO 写在区间起点。
enum class ImuRateSource
{
  IntervalHead,
  IntervalTail
};

// 按 Pose6D 轨迹把点补偿到扫描结束时刻的雷达系。
// 点的 curvature 是相对轨迹时间原点的毫秒。不改滤波器状态。
void undistortToScanEnd(PointCloudXYZI &cloud, const std::vector<Pose6D> &imu_pose, const M3D &lidar_r_wrt_imu,
                        const V3D &lidar_t_wrt_imu, const M3D &rot_end, const V3D &pos_end, ImuRateSource rate_source);

#endif  // LIDAR_UNDISTORT_H_
