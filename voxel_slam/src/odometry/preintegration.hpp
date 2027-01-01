#ifndef ODOMETRY_PREINTEGRATION_HPP
#define ODOMETRY_PREINTEGRATION_HPP

/**
 * @file preintegration.hpp
 * @brief IMU 预积分及其雅可比 / 协方差传播
 */

#include <deque>

#include "common/imu_sample.hpp"
#include "common/slam_params.hpp"
#include "common/imu_state.hpp"
#include "common/point_cluster.hpp"
#include "common/point_types.hpp"
#include "common/so3.hpp"
#include "common/voxel_downsample.hpp"
#include "common/voxel_index.hpp"

/**
 * @class ImuPreintegration
 * @brief 两关键帧之间的 IMU 预积分量
 */
class ImuPreintegration
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Eigen::Matrix3d r_delta_;
  Eigen::Vector3d p_delta_, v_delta_;
  Eigen::Vector3d bg, ba;

  Eigen::Matrix3d r_bg_;
  Eigen::Matrix3d p_bg_, p_ba_;
  Eigen::Matrix3d v_bg_, v_ba_;

  double dtime_;

  Eigen::Vector3d dbg, dba;
  Eigen::Vector3d dbg_buf_, dba_buf_;

  Eigen::Matrix<double, kDim, kDim> cov;

  std::deque<ImuSamplePtr> imus_;
  ImuPreintegrationParams * imu_params_ = nullptr;

  ImuPreintegration(const Eigen::Vector3d & bg1 = Eigen::Vector3d::Zero(),
                    const Eigen::Vector3d & ba1 = Eigen::Vector3d::Zero(),
                    ImuPreintegrationParams * imu_params = nullptr);

  void pushImu(std::deque<ImuSamplePtr> & imus);
  void addImu(Eigen::Vector3d & cur_gyr, Eigen::Vector3d & cur_acc, double dt);

  double giveEvaluate(ImuState & st1,
                      ImuState & st2,
                      Eigen::MatrixXd & jtj,
                      Eigen::VectorXd & gg,
                      bool jac_enable);

  double giveEvaluateG(ImuState & st1,
                       ImuState & st2,
                       Eigen::MatrixXd & jtj,
                       Eigen::VectorXd & gg,
                       bool jac_enable);

  void updateState(const Eigen::Matrix<double, kDim, 1> & dxi);
  void merge(ImuPreintegration & imu2);
};

#endif  // ODOMETRY_PREINTEGRATION_HPP
