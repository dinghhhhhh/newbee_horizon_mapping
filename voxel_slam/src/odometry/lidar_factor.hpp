/**
 * @file lidar_factor.hpp
 * @brief 体素平面残差因子（窗口 BA / LIO）
 */

#ifndef ODOMETRY_LIDAR_FACTOR_HPP
#define ODOMETRY_LIDAR_FACTOR_HPP

#include <Eigen/Eigenvalues>

#include "odometry/point_with_variance.hpp"
#include "common/imu_state.hpp"
#include "common/point_cluster.hpp"
#include "common/point_types.hpp"
#include "common/so3.hpp"
#include "common/voxel_downsample.hpp"
#include "common/voxel_index.hpp"

/**
 * @class LidarFactor
 * @brief 激光平面因子：累积体素并评估残差与导数
 */
// The LiDAR BA factor in optimization
class LidarFactor
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  std::vector<PointCluster> sig_vecs_;  // 各体素固定点簇（地图侧统计）
  std::vector<std::vector<PointCluster>> plvec_voxels_;  // 窗口内各帧在体素中的点簇
  std::vector<double> coeffs_;                           // 残差权重系数
  PLV(3) eig_values_;                                    // 合并协方差的特征值
  PLM(3) eig_vectors_;                                   // 合并协方差的特征向量
  std::vector<PointCluster> pcr_adds_;                   // 合并后的点簇统计
  int win_size_;                                         // 滑动窗口大小

  /** @brief 构造因子，指定窗口长度 */
  LidarFactor(int _w);

  /**
   * @brief 压入一个体素的平面观测
   * @param vec_orig 窗口内各帧原始点簇
   * @param fix 固定地图侧点簇
   * @param coe 残差权重
   * @param eig_value_ / eig_vector_ 合并协方差特征分解结果
   * @param pcr_add_ 合并点簇
   */
  void pushVoxel(std::vector<PointCluster> & vec_orig,
                 PointCluster & fix,
                 double coe,
                 Eigen::Vector3d & eig_value_,
                 Eigen::Matrix3d & eig_vector_,
                 PointCluster & pcr_add_);

  /**
   * @brief 累积 Hessian、Jacobian 与残差（解析导数）
   * @param xs 窗口内状态
   * @param head / end 体素子区间 [head, end)
   */
  void accEvaluate2(const std::vector<ImuState> & xs,
                    int head,
                    int end,
                    Eigen::MatrixXd & Hess,
                    Eigen::VectorXd & JacT,
                    double & residual);

  /** @brief 仅计算平面特征值残差，并刷新特征分解缓存 */
  void evaluateOnlyResidual(const std::vector<ImuState> & xs, int head, int end, double & residual);

  /** @brief 清空已累积的体素观测 */
  void clear();

  ~LidarFactor();
};

#endif  // ODOMETRY_LIDAR_FACTOR_HPP
