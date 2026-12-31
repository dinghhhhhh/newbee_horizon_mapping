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
  static bool pl_ready = false;

  if (!pl_ready)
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

    pl_ready = true;
  }

  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!pl_ready || imu_last_time_ <= p_imu.pcl_end_time_)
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

    if (imu_buf_.empty())
    {
      printf("imu buf empty\n");
      exit(0);
    }
  }

  pl_ready = false;
  return imus.size() > 4;
}
