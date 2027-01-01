/**
 * @file sensor_sync.hpp
 * @brief 点云 / IMU 缓冲与时间同步
 */

#ifndef ODOMETRY_SENSOR_SYNC_HPP
#define ODOMETRY_SENSOR_SYNC_HPP

#include <cstddef>
#include <deque>
#include <mutex>

#include "odometry/ekf_imu.hpp"
#include "common/imu_sample.hpp"
#include "common/imu_state.hpp"
#include "common/point_cluster.hpp"
#include "common/point_types.hpp"
#include "common/so3.hpp"
#include "common/voxel_downsample.hpp"
#include "common/voxel_index.hpp"

class SensorSync
{
public:
  void pushImu(const ImuSamplePtr & sample);
  void pushLidar(const pcl::PointCloud<PointType>::Ptr & pl_ptr, double t0);
  bool syncPackages(pcl::PointCloud<PointType>::Ptr & pl_ptr,
                    std::deque<ImuSamplePtr> & imus,
                    ImuEkf & p_imu);

  int point_notime_ = 0;
  double last_pcl_time_ = -1;

  size_t lidarBuffered() const;
  size_t imuBuffered() const;
  size_t droppedLidar() const;
  size_t droppedImu() const;

private:
  mutable std::mutex mutex_;
  std::deque<ImuSamplePtr> imu_buf_;
  std::deque<pcl::PointCloud<PointType>::Ptr> pcl_buf_;
  std::deque<double> time_buf_;
  double imu_last_time_ = -1;
  bool pl_ready_ = false;
  size_t dropped_lidar_ = 0;
  size_t dropped_imu_ = 0;
};

#endif  // ODOMETRY_SENSOR_SYNC_HPP
