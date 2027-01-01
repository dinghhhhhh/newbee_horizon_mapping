/**
 * @file point_variance.hpp
 * @brief 激光点测距/角度噪声建模与世界系协方差更新
 */

#ifndef ODOMETRY_POINT_VARIANCE_HPP
#define ODOMETRY_POINT_VARIANCE_HPP

#include "odometry/ekf_imu.hpp"
#include "odometry/point_with_variance.hpp"
#include "common/imu_state.hpp"
#include "common/point_cluster.hpp"
#include "common/point_types.hpp"
#include "common/so3.hpp"
#include "common/voxel_downsample.hpp"
#include "common/voxel_index.hpp"

/**
 * @brief 由测距与角度噪声计算体坐标系点协方差
 * @param pb 体坐标系点（若 z=0 会被微调避免除零）
 * @param range_inc 测距相对标准差
 * @param degree_inc 角度标准差（度）
 * @param var 输出 3×3 协方差
 */
void calcBodyVar(Eigen::Vector3d & pb,
                 const float range_inc,
                 const float degree_inc,
                 Eigen::Matrix3d & var);

// Compute the variance of the each point
/**
 * @brief 初始化点协方差并变换到 IMU/外参坐标系
 * @param ext 雷达到 IMU 外参
 * @param pl_cur 降采样后的当前帧点云
 * @param pptr 输出带协方差点向量
 */
void varInit(ImuState & ext,
             pcl::PointCloud<PointType> & pl_cur,
             PVecPtr pptr,
             double dept_err,
             double beam_err);

/**
 * @brief 将点协方差与坐标更新到世界系，并填充世界坐标列表
 * @param pptr 输入输出点向量
 * @param x_curr_ 当前状态（含姿态协方差）
 * @param pwld 输出世界坐标系点坐标
 */
void pvecUpdate(PVecPtr pptr, ImuState & x_curr_, PLV(3) & pwld);

#endif  // ODOMETRY_POINT_VARIANCE_HPP
