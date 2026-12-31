/**
 * @file point_types.hpp
 * @brief Voxel-SLAM 公共点类型与对齐容器别名
 */

#ifndef COMMON_POINT_TYPES_HPP
#define COMMON_POINT_TYPES_HPP

#include <memory>
#include <vector>

#include <Eigen/Core>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

constexpr double kGravity = 9.8;  // 重力加速度 (m/s^2)
constexpr int kDim = 15;          // IMU 状态维度 (R,p,v,bg,ba)
constexpr int kNmatch = 5;        // 匹配邻域点数

typedef pcl::PointXYZINormal PointType;  // XYZ + intensity + normal

#define PLM(a) \
  std::vector<Eigen::Matrix<double, a, a>, Eigen::aligned_allocator<Eigen::Matrix<double, a, a>>>
#define PLV(a) \
  std::vector<Eigen::Matrix<double, a, 1>, Eigen::aligned_allocator<Eigen::Matrix<double, a, 1>>>

#endif  // COMMON_POINT_TYPES_HPP
