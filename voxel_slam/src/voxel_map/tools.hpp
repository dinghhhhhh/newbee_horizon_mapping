/**
 * @file tools.hpp
 * @brief 兼容入口：聚合拆分后的公共类型与数学工具
 */

#ifndef VOXEL_MAP_TOOLS_HPP
#define VOXEL_MAP_TOOLS_HPP

#include "imu_state.hpp"
#include "point_cluster.hpp"
#include "point_types.hpp"
#include "so3.hpp"
#include "voxel_downsample.hpp"
#include "voxel_index.hpp"

// 旧代码把 i33 当对象用：i33 * dt。保留该写法，避免大面积改公式。
static const Eigen::Matrix3d i33 = Eigen::Matrix3d::Identity();

#endif  // VOXEL_MAP_TOOLS_HPP
