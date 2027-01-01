/**
 * @file ba_optimizer.hpp
 * @brief 体素平面 BA 优化器：纯雷达 / 雷达-IMU / 含重力的阻尼迭代
 */

#ifndef MAPPING_BA_OPTIMIZER_HPP
#define MAPPING_BA_OPTIMIZER_HPP

#include <memory>
#include <thread>

#include <Eigen/Eigenvalues>

#include "odometry/lidar_factor.hpp"
#include "odometry/preintegration.hpp"

constexpr int kDvel = 6;  // 单帧位姿雅可比维度 (δR, δp)

/**
 * @class LidarBaOptimizer
 * @brief 仅雷达平面因子的滑动窗口 BA
 *
 * 多线程累加 Hessian/雅可比，阻尼迭代更新各帧 (R, p)。
 */
// The LM optimizer for LiDAR BA
class LidarBaOptimizer
{
public:
  int win_size_, jac_leng_, thd_num_ = 2;  // 窗口长 / 雅可比总维 / 线程数

  /** @brief 多线程划分体素因子，累加 Hess 与 JacT；返回当前残差和 */
  double divideThread(std::vector<ImuState> & x_stats,
                      LidarFactor & voxhess,
                      Eigen::MatrixXd & Hess,
                      Eigen::VectorXd & JacT);

  /** @brief 仅评估残差（不组装 Hessian），用于 LM 试探步 */
  double onlyResidual(std::vector<ImuState> & x_stats, LidarFactor & voxhess);

  /**
   * @brief 阻尼高斯-牛顿迭代求解位姿
   * @return 是否收敛（未发生拒绝步）
   */
  bool dampingIter(std::vector<ImuState> & x_stats,
                   LidarFactor & voxhess,
                   Eigen::MatrixXd * hess,
                   std::vector<double> & resis,
                   int max_iter = 3,
                   bool is_display = false);
};

/**
 * @class LidarInertialBaOptimizer
 * @brief 雷达平面 + IMU 预积分联合 BA
 *
 * 状态维度为 win_size_×kDim；固定首帧，联合优化位姿、速度与偏置。
 */
// The LiDAR-Inertial BA optimizer
class LidarInertialBaOptimizer
{
public:
  int win_size_, jac_leng_, imu_leng_;
  double imu_coef_ = 1e-4;  // IMU 残差相对雷达残差的权重

  /** @brief 将雷达 6 维块累加到 IMU kDim 维 Hessian/雅可比对应位置 */
  void hessPlus(Eigen::MatrixXd & Hess,
                Eigen::VectorXd & JacT,
                Eigen::MatrixXd & hs,
                Eigen::VectorXd & js);

  /** @brief 并行累加雷达因子，并串行叠加 IMU 预积分因子 */
  double divideThread(std::vector<ImuState> & x_stats,
                      LidarFactor & voxhess,
                      std::deque<std::unique_ptr<ImuPreintegration>> & imus_factor,
                      Eigen::MatrixXd & Hess,
                      Eigen::VectorXd & JacT);

  /** @brief 仅评估雷达+IMU 残差 */
  double onlyResidual(std::vector<ImuState> & x_stats,
                      LidarFactor & voxhess,
                      std::deque<std::unique_ptr<ImuPreintegration>> & imus_factor);

  /** @brief 阻尼迭代更新完整 IMU 状态，并同步预积分线性化点 */
  void dampingIter(std::vector<ImuState> & x_stats,
                   LidarFactor & voxhess,
                   std::deque<std::unique_ptr<ImuPreintegration>> & imus_factor,
                   Eigen::MatrixXd * hess);
};

/**
 * @class LidarInertialGravityBaOptimizer
 * @brief 含重力方向参数化的雷达-IMU BA
 *
 * 在 LidarInertialBaOptimizer 基础上扩展重力相关状态与残差。
 */
// The LiDAR-Inertial BA optimizer with gravity optimization

class LidarInertialGravityBaOptimizer
{
public:
  int win_size_, jac_leng_, imu_leng_;
  double imu_coef_ = 1e-4;

  /** @brief 将雷达块累加到联合 Hessian（同 LidarInertialBaOptimizer） */
  void hessPlus(Eigen::MatrixXd & Hess,
                Eigen::VectorXd & JacT,
                Eigen::MatrixXd & hs,
                Eigen::VectorXd & js);

  /** @brief 多线程累加雷达+IMU（含重力）因子 */
  double divideThread(std::vector<ImuState> & x_stats,
                      LidarFactor & voxhess,
                      std::deque<std::unique_ptr<ImuPreintegration>> & imus_factor,
                      Eigen::MatrixXd & Hess,
                      Eigen::VectorXd & JacT);

  /** @brief 仅评估残差 */
  double onlyResidual(std::vector<ImuState> & x_stats,
                      LidarFactor & voxhess,
                      std::deque<std::unique_ptr<ImuPreintegration>> & imus_factor);

  /**
   * @brief 阻尼迭代；resis 记录残差序列
   * @param max_iter 最大迭代次数，默认 2
   */
  void dampingIter(std::vector<ImuState> & x_stats,
                   LidarFactor & voxhess,
                   std::deque<std::unique_ptr<ImuPreintegration>> & imus_factor,
                   std::vector<double> & resis,
                   Eigen::MatrixXd * hess,
                   int max_iter = 2);
};

#endif  // MAPPING_BA_OPTIMIZER_HPP
