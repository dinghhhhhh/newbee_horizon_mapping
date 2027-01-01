/**
 * @file point_with_variance.hpp
 * @brief 带协方差的点、平面模型与体素相关全局参数
 */

#ifndef ODOMETRY_POINT_WITH_VARIANCE_HPP
#define ODOMETRY_POINT_WITH_VARIANCE_HPP

#include <unordered_map>

#include <Eigen/Eigenvalues>

#include "common/slam_params.hpp"
#include "common/imu_state.hpp"
#include "common/point_cluster.hpp"
#include "common/point_types.hpp"
#include "common/so3.hpp"
#include "common/voxel_downsample.hpp"
#include "common/voxel_index.hpp"

/**
 * @struct PointVar
 * @brief 带 3×3 协方差的三维点
 */
struct PointVar
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Eigen::Vector3d pnt;  // 点坐标
  Eigen::Matrix3d var;  // 点协方差
};

using PVec = std::vector<PointVar>;
using PVecPtr = std::shared_ptr<std::vector<PointVar>>;

/**
 * @brief 对带协方差点云做体素降采样（同体素内均值融合）
 * @param pvec 输入点（带方差）
 * @param voxel_size 体素边长
 * @param pl_keep 输出降采样点云（方差对角元写入 normal_x/y/z）
 */
void downSamplingPvec(PVec & pvec, double voxel_size, pcl::PointCloud<PointType> & pl_keep);

/**
 * @struct Plane
 * @brief 局部平面模型及其不确定性
 */
struct Plane
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Eigen::Vector3d center = Eigen::Vector3d::Zero();  // 平面中心
  Eigen::Vector3d normal = Eigen::Vector3d::Zero();  // 平面法向
  Eigen::Matrix<double, 6, 6> plane_var;             // 平面参数协方差
  float radius = 0;                                  // 平面有效半径
  bool is_plane = false;                             // 是否判定为有效平面

  Plane()
  {
    plane_var.setZero();
  }
};

/**
 * @brief 由点方差构造 9×9 协方差块（用于平面参数传播）
 * @param pv 输入点及方差
 * @param bcov 输出协方差块
 * @param vec 相对平面中心的向量
 */
void bfVar(const PointVar & pv, Eigen::Matrix<double, 9, 9> & bcov, const Eigen::Vector3d & vec);

#endif  // ODOMETRY_POINT_WITH_VARIANCE_HPP
