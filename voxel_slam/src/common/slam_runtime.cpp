#include <chrono>

#include "slam_runtime.hpp"

namespace
{
SlamSink * g_slam_sink = nullptr;
}

void setSlamSink(SlamSink * sink)
{
  g_slam_sink = sink;
}

SlamSink * slamSink()
{
  return g_slam_sink;
}

double nowSec()
{
  if (g_slam_sink != nullptr)
  {
    return g_slam_sink->nowSec();
  }
  const auto now = std::chrono::system_clock::now().time_since_epoch();
  return std::chrono::duration<double>(now).count();
}

bool slamOk()
{
  return g_slam_sink != nullptr && g_slam_sink->ok();
}

void slamLogWarn(const std::string & msg)
{
  if (g_slam_sink != nullptr)
  {
    g_slam_sink->logWarn(msg);
  }
}

void publishTf(const Eigen::Matrix3d & rot, const Eigen::Vector3d & pos)
{
  if (g_slam_sink != nullptr)
  {
    g_slam_sink->publishTf(rot, pos);
  }
}

void publishPointCloud(CloudId id, const pcl::PointCloud<PointType> & pl)
{
  if (g_slam_sink != nullptr)
  {
    g_slam_sink->publishCloud(id, pl);
  }
}

void publishPointCloud(CloudId id, const pcl::PointCloud<pcl::PointXYZI> & pl)
{
  if (g_slam_sink != nullptr)
  {
    g_slam_sink->publishCloud(id, pl);
  }
}
