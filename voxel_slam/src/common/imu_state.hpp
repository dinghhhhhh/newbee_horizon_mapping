/**
 * @file imu_state.hpp
 * @brief 滑动窗口 IMU / 位姿状态
 */

#ifndef COMMON_IMU_STATE_HPP
#define COMMON_IMU_STATE_HPP

#include "common/point_types.hpp"
#include "common/so3.hpp"

/**
 * @struct ImuState
 * @brief 单帧 IMU 状态：姿态、位置、速度、偏置、重力与协方差
 */
struct ImuState
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  double t;
  Eigen::Matrix3d R;
  Eigen::Vector3d p;
  Eigen::Vector3d v;
  Eigen::Vector3d bg;
  Eigen::Vector3d ba;
  Eigen::Vector3d g;
  Eigen::Matrix<double, kDim, kDim> cov;

  ImuState()
  {
    setZero();
  }

  ImuState(double t_in,
           const Eigen::Matrix3d & r_in,
           const Eigen::Vector3d & p_in,
           const Eigen::Vector3d & v_in,
           const Eigen::Vector3d & bg_in,
           const Eigen::Vector3d & ba_in,
           const Eigen::Vector3d & g_in = Eigen::Vector3d(0, 0, -kGravity))
  : t(t_in),
    R(r_in),
    p(p_in),
    v(v_in),
    bg(bg_in),
    ba(ba_in),
    g(g_in)
  {
  }

  /** @brief 右扰动更新：R ← R·expMap(δθ)，其余状态线性累加 */
  ImuState & operator+=(const Eigen::Matrix<double, kDim, 1> & ist)
  {
    this->R = this->R * expMap(ist.block<3, 1>(0, 0));
    this->p += ist.block<3, 1>(3, 0);
    this->v += ist.block<3, 1>(6, 0);
    this->bg += ist.block<3, 1>(9, 0);
    this->ba += ist.block<3, 1>(12, 0);
    return *this;
  }

  /** @brief 相对误差：本状态相对参考 b 的流形差 */
  Eigen::Matrix<double, kDim, 1> operator-(const ImuState & b)
  {
    Eigen::Matrix<double, kDim, 1> a;
    a.block<3, 1>(0, 0) = logMap(b.R.transpose() * this->R);
    a.block<3, 1>(3, 0) = this->p - b.p;
    a.block<3, 1>(6, 0) = this->v - b.v;
    a.block<3, 1>(9, 0) = this->bg - b.bg;
    a.block<3, 1>(12, 0) = this->ba - b.ba;
    return a;
  }

  ImuState & operator=(const ImuState & b)
  {
    this->R = b.R;
    this->p = b.p;
    this->v = b.v;
    this->bg = b.bg;
    this->ba = b.ba;
    this->g = b.g;
    this->t = b.t;
    this->cov = b.cov;
    return *this;
  }

  /** @brief 重置姿态/速度/偏置，并给出较小初始协方差 */
  void setZero()
  {
    t = 0;
    R.setIdentity();
    p.setZero();
    v.setZero();
    bg.setZero();
    ba.setZero();
    cov.setIdentity();
    cov *= 0.0001;
    cov.block<6, 6>(9, 9) = Eigen::Matrix<double, 6, 6>::Identity() * 0.00001;
  }
};

#endif  // COMMON_IMU_STATE_HPP
