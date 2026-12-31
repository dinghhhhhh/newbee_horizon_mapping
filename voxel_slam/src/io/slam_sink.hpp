/**
 * @file slam_sink.hpp
 * @brief 算法输出接口：时钟、退出、日志、点云与 TF
 */

#ifndef IO_SLAM_SINK_HPP
#define IO_SLAM_SINK_HPP

#include <string>

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "point_types.hpp"

enum class CloudId
{
  Scan,
  Cmap,
  Pmap,
  Init,
  Test,
  CurrPath,
  PrevPath
};

/** @brief 算法侧观察者接口，由 VoxelSlamNode 实现 */
class SlamSink
{
public:
  virtual ~SlamSink() = default;

  virtual double nowSec() const = 0;
  virtual bool ok() const = 0;
  virtual void logWarn(const std::string & msg) = 0;
  virtual void publishTf(const Eigen::Matrix3d & rot, const Eigen::Vector3d & pos) = 0;
  virtual void publishCloud(CloudId id, const pcl::PointCloud<PointType> & pl) = 0;
  virtual void publishCloud(CloudId id, const pcl::PointCloud<pcl::PointXYZI> & pl) = 0;
};

#endif  // IO_SLAM_SINK_HPP
