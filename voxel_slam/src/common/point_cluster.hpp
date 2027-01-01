/**
 * @file point_cluster.hpp
 * @brief BALM2 点簇：用二阶矩聚合点云，避免 BA 枚举原始点
 */

#ifndef COMMON_POINT_CLUSTER_HPP
#define COMMON_POINT_CLUSTER_HPP

#include "common/imu_state.hpp"

class PointCluster
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  Eigen::Matrix3d P;  // 二阶矩 Σ x xᵀ
  Eigen::Vector3d v;  // 一阶矩 Σ x
  int N;              // 点数

  PointCluster()
  {
    P.setZero();
    v.setZero();
    N = 0;
  }

  void clear()
  {
    P.setZero();
    v.setZero();
    N = 0;
  }

  void push(const Eigen::Vector3d & vec)
  {
    N++;
    P += vec * vec.transpose();
    v += vec;
  }

  Eigen::Matrix3d cov()
  {
    Eigen::Vector3d center = v / N;
    return P / N - center * center.transpose();
  }

  PointCluster & operator+=(const PointCluster & sigv)
  {
    this->P += sigv.P;
    this->v += sigv.v;
    this->N += sigv.N;
    return *this;
  }

  PointCluster & operator-=(const PointCluster & sigv)
  {
    this->P -= sigv.P;
    this->v -= sigv.v;
    this->N -= sigv.N;
    return *this;
  }

  void transform(const PointCluster & sigv, const ImuState & stat)
  {
    N = sigv.N;
    v = stat.R * sigv.v + N * stat.p;
    Eigen::Matrix3d rp = stat.R * sigv.v * stat.p.transpose();
    P =
      stat.R * sigv.P * stat.R.transpose() + rp + rp.transpose() + N * stat.p * stat.p.transpose();
  }
};

#endif  // COMMON_POINT_CLUSTER_HPP
