/**
 * @file slam_runtime.hpp
 * @brief 算法侧运行时转发：把时钟、日志和发布交给 SlamSink
 */

#ifndef COMMON_SLAM_RUNTIME_HPP
#define COMMON_SLAM_RUNTIME_HPP

#include <string>

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "point_types.hpp"
#include "slam_sink.hpp"

void setSlamSink(SlamSink * sink);
SlamSink * slamSink();

double nowSec();
bool slamOk();
void slamLogWarn(const std::string & msg);
void publishTf(const Eigen::Matrix3d & rot, const Eigen::Vector3d & pos);
void publishPointCloud(CloudId id, const pcl::PointCloud<PointType> & pl);
void publishPointCloud(CloudId id, const pcl::PointCloud<pcl::PointXYZI> & pl);

template<typename PointT>
void pubPlFunc(pcl::PointCloud<PointT> & pl, CloudId id)
{
  pl.height = 1;
  pl.width = pl.size();
  publishPointCloud(id, pl);
}

#endif  // COMMON_SLAM_RUNTIME_HPP
