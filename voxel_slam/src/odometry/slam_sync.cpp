#include "slam_sync.hpp"

using namespace std;

mutex mBuf;
deque<ImuSamplePtr> imu_buf;
deque<pcl::PointCloud<PointType>::Ptr> pcl_buf;
deque<double> time_buf;

double imu_last_time = -1;
int point_notime_ = 0;
double last_pcl_time = -1;

void pushImu(const ImuSamplePtr & sample)
{
  mBuf.lock();
  imu_last_time = sample->t;
  imu_buf.push_back(sample);
  mBuf.unlock();
}

void pushLidar(const pcl::PointCloud<PointType>::Ptr & pl_ptr, double t0)
{
  mBuf.lock();
  time_buf.push_back(t0);
  pcl_buf.push_back(pl_ptr);
  mBuf.unlock();
}

bool syncPackages(pcl::PointCloud<PointType>::Ptr & pl_ptr,
                  deque<ImuSamplePtr> & imus,
                  ImuEkf & p_imu)
{
  static bool pl_ready = false;

  // Step 1：取出一帧点云并确定起止时间
  if (!pl_ready)
  {
    if (pcl_buf.empty())
      return false;

    mBuf.lock();
    pl_ptr = pcl_buf.front();
    p_imu.pcl_beg_time_ = time_buf.front();
    pcl_buf.pop_front();
    time_buf.pop_front();
    mBuf.unlock();

    p_imu.pcl_end_time_ = p_imu.pcl_beg_time_ + pl_ptr->back().curvature;

    // 无点时间戳时用相邻帧头时间近似扫描区间
    if (point_notime_)
    {
      if (last_pcl_time < 0)
      {
        last_pcl_time = p_imu.pcl_beg_time_;
        return false;
      }

      p_imu.pcl_end_time_ = p_imu.pcl_beg_time_;
      p_imu.pcl_beg_time_ = last_pcl_time;
      last_pcl_time = p_imu.pcl_end_time_;
    }

    pl_ready = true;
  }

  if (!pl_ready || imu_last_time <= p_imu.pcl_end_time_)
    return false;

  // Step 2：抽取覆盖点云时间窗的 IMU
  mBuf.lock();
  double imu_time = imu_buf.front()->t;
  while ((!imu_buf.empty()) && (imu_time < p_imu.pcl_end_time_))
  {
    imu_time = imu_buf.front()->t;
    if (imu_time > p_imu.pcl_end_time_)
      break;
    imus.push_back(imu_buf.front());
    imu_buf.pop_front();
  }
  mBuf.unlock();

  if (imu_buf.empty())
  {
    printf("imu buf empty\n");
    exit(0);
  }

  pl_ready = false;

  if (imus.size() > 4)
    return true;
  else
    return false;
}
