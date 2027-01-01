/**
 * @file plane_icp.hpp
 * @brief 回环点-面 ICP 精化
 */

#ifndef LOOP_PLANE_ICP_HPP
#define LOOP_PLANE_ICP_HPP

#include <utility>

#include <Eigen/Core>
#include <Eigen/Eigenvalues>
#include <pcl/point_cloud.h>

#include "common/imu_state.hpp"
#include "common/point_cluster.hpp"
#include "common/point_types.hpp"
#include "common/so3.hpp"
#include "common/voxel_downsample.hpp"
#include "common/voxel_index.hpp"

/** @brief 基于法向一致性的点-面 ICP，精化回环相对位姿 */
bool icpNormal(pcl::PointCloud<PointType> & pl_src,
               pcl::PointCloud<PointType> & pl_tar,
               std::pair<Eigen::Vector3d, Eigen::Matrix3d> & pose,
               double icp_eigval);

#endif  // LOOP_PLANE_ICP_HPP
