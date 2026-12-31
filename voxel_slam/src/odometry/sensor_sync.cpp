#include "sensor_sync.hpp"

void SensorSync::pushImu(const ImuSamplePtr & sample)
{
  std::lock_guard<std::mutex> lock(mutex_);
  imu_last_time_ = sample->t;
  imu_buf_.push_back(sample);
}

void SensorSync::pushLidar(const pcl::PointCloud<PointType>::Ptr & pl_ptr, double t0)
{
  std::lock_guard<std::mutex> lock(mutex_);
  time_buf_.push_back(t0);
  pcl_buf_.push_back(pl_ptr);
}

bool SensorSync::syncPackages(pcl::PointCloud<PointType>::Ptr & pl_ptr,
                              std::deque<ImuSamplePtr> & imus,
                              ImuEkf & p_imu)
{
  if (!pl_ready_)
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (pcl_buf_.empty())
    {
      return false;
    }
    pl_ptr = pcl_buf_.front();
    p_imu.pcl_beg_time_ = time_buf_.front();
    pcl_buf_.pop_front();
    time_buf_.pop_front();

    if (pl_ptr == nullptr || pl_ptr->empty())
    {
      return false;
    }

    p_imu.pcl_end_time_ = p_imu.pcl_beg_time_ + pl_ptr->back().curvature;

    if (point_notime_)
    {
      if (last_pcl_time_ < 0)
      {
        last_pcl_time_ = p_imu.pcl_beg_time_;
        return false;
      }
      p_imu.pcl_end_time_ = p_imu.pcl_beg_time_;
      p_imu.pcl_beg_time_ = last_pcl_time_;
      last_pcl_time_ = p_imu.pcl_end_time_;
    }

    pl_ready_ = true;
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!pl_ready_ || imu_buf_.empty() || imu_last_time_ <= p_imu.pcl_end_time_)
    {
      return false;
    }

    double imu_time = imu_buf_.front()->t;
    while ((!imu_buf_.empty()) && (imu_time < p_imu.pcl_end_time_))
    {
      imu_time = imu_buf_.front()->t;
      if (imu_time > p_imu.pcl_end_time_)
      {
        break;
      }
      imus.push_back(imu_buf_.front());
      imu_buf_.pop_front();
    }

    // IMU 短暂中断时继续等待，不能结束组件进程。
    if (imu_buf_.empty())
    {
      return false;
    }
  }

  pl_ready_ = false;
  return imus.size() > 4;
}
