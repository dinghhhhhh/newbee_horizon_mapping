#include <chrono>

#include "common/slam_runtime.hpp"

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
  publishTf(rot, pos, nowSec());
}

void publishTf(const Eigen::Matrix3d & rot, const Eigen::Vector3d & pos, double stamp_sec)
{
  if (g_slam_sink != nullptr)
  {
    g_slam_sink->publishTf(rot, pos, stamp_sec);
  }
}

void publishOdometry(const ImuState & state)
{
  if (g_slam_sink != nullptr)
  {
    g_slam_sink->publishOdometry(state);
  }
}

void appendPath(const ImuState & state)
{
  if (g_slam_sink != nullptr)
  {
    g_slam_sink->appendPath(state);
  }
}

void resetPath(const std::vector<ImuState> & states)
{
  if (g_slam_sink != nullptr)
  {
    g_slam_sink->resetPath(states);
  }
}

void publishStatus(SlamStatus status, const std::string & message, double stamp_sec)
{
  if (g_slam_sink != nullptr)
  {
    g_slam_sink->publishStatus(status, message, stamp_sec);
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
