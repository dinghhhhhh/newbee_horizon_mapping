/**
 * @file slam_runtime.hpp
 * @brief 算法侧运行时转发：把时钟、日志和发布交给 SlamSink
 */

#ifndef COMMON_SLAM_RUNTIME_HPP
#define COMMON_SLAM_RUNTIME_HPP

#include <string>
#include <vector>

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "common/imu_state.hpp"
#include "common/point_types.hpp"
#include "io/slam_sink.hpp"
#include "common/slam_status.hpp"

void setSlamSink(SlamSink * sink);
SlamSink * slamSink();

double nowSec();
bool slamOk();
void slamLogWarn(const std::string & msg);
void publishTf(const Eigen::Matrix3d & rot, const Eigen::Vector3d & pos);
void publishTf(const Eigen::Matrix3d & rot, const Eigen::Vector3d & pos, double stamp_sec);
void publishPointCloud(CloudId id, const pcl::PointCloud<PointType> & pl);
void publishPointCloud(CloudId id, const pcl::PointCloud<pcl::PointXYZI> & pl);
void publishOdometry(const ImuState & state);
void appendPath(const ImuState & state);
void resetPath(const std::vector<ImuState> & states);
void publishStatus(SlamStatus status, const std::string & message, double stamp_sec);

template<typename PointT>
void pubPlFunc(pcl::PointCloud<PointT> & pl, CloudId id)
{
  pl.height = 1;
  pl.width = pl.size();
  publishPointCloud(id, pl);
}

#endif  // COMMON_SLAM_RUNTIME_HPP
