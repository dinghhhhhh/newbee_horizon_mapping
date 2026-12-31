/**
 * @file sensor_sync.hpp
 * @brief 点云 / IMU 缓冲与时间同步
 */

#ifndef ODOMETRY_SENSOR_SYNC_HPP
#define ODOMETRY_SENSOR_SYNC_HPP

#include <deque>
#include <mutex>

#include "ekf_imu.hpp"
#include "imu_sample.hpp"
#include "tools.hpp"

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

private:
  std::mutex mutex_;
  std::deque<ImuSamplePtr> imu_buf_;
  std::deque<pcl::PointCloud<PointType>::Ptr> pcl_buf_;
  std::deque<double> time_buf_;
  double imu_last_time_ = -1;
  bool pl_ready_ = false;
};

#endif  // ODOMETRY_SENSOR_SYNC_HPP
