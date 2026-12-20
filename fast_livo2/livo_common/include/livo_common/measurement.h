/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef MEASUREMENT_H
#define MEASUREMENT_H

#include <livo_common/filter_state.h>

// 由 img_en / lidar_en / imu_en 在启动时选定，运行中不再切换。
enum SlamMode
{
  ONLY_LO = 0,  // 无 IMU、无图像，只做雷达里程计
  ONLY_LIO = 1, // 雷达 + IMU，整帧扫描一次更新
  LIVO = 2      // 雷达 + IMU + 相机，按图像时刻把扫描切成 LIO / VIO 两段
};

// 当前这一拍要做的更新类型。LIVO 模式下 LIO 与 VIO 交替出现。
enum EkfState
{
  WAIT = 0,
  VIO = 1,
  LIO = 2,
  LO = 3
};

// 一次 LIO 或 VIO 更新用到的测量。LIO 带 IMU 队列；VIO 带图像，IMU 队列通常为空。
struct UpdateMeasurement
{
  double vio_time; // 图像曝光中心时刻（已加 img_time_offset 与 exposure_time_init）
  double lio_time; // 本次 LIO 更新对应的扫描结束时刻，或切到图像时刻
  deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu;
  cv::Mat img;
  UpdateMeasurement()
  {
    vio_time = 0.0;
    lio_time = 0.0;
  };
};

// 一帧雷达及其被切出来的子测量。LIVO 下 pcl_proc_cur 是当前 LIO 段，pcl_proc_next 留给下一段。
struct ScanMeasurement
{
  double lidar_frame_beg_time;
  double lidar_frame_end_time;
  double last_lio_update_time; // 上一次 LIO/VIO 传播结束时刻，切点时间相对它计算
  PointCloudXYZI::Ptr lidar;
  PointCloudXYZI::Ptr pcl_proc_cur;
  PointCloudXYZI::Ptr pcl_proc_next;
  deque<struct UpdateMeasurement> measures;
  EkfState lio_vio_flg;
  int lidar_scan_index_now;

  ScanMeasurement()
  {
    lidar_frame_beg_time = -0.0;
    lidar_frame_end_time = 0.0;
    last_lio_update_time = -1.0;
    lio_vio_flg = WAIT;
    this->lidar.reset(new PointCloudXYZI());
    this->pcl_proc_cur.reset(new PointCloudXYZI());
    this->pcl_proc_next.reset(new PointCloudXYZI());
    this->measures.clear();
    lidar_scan_index_now = 0;
    last_lio_update_time = -1.0;
  };
};

#endif
