/**
 * @file so3.hpp
 * @brief SO(3) 指数/对数映射、反对称矩阵与右雅可比
 */

#ifndef COMMON_SO3_HPP
#define COMMON_SO3_HPP

#include <cmath>

#include <Eigen/Core>
#include <Eigen/Geometry>

// 旧代码把 i33 当对象用：i33 * dt。保留该写法，避免大面积改公式。
static const Eigen::Matrix3d i33 = Eigen::Matrix3d::Identity();

#define SKEW_SYM_MATRX(v) 0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0

/** @brief SO(3) 指数映射：轴角向量 → 旋转矩阵 */
inline Eigen::Matrix3d expMap(const Eigen::Vector3d & ang)
{
  const double ang_norm = ang.norm();
  if (ang_norm >= 1e-11)
  {
    const Eigen::Vector3d r_axis = ang / ang_norm;
    Eigen::Matrix3d k;
    k << SKEW_SYM_MATRX(r_axis);
    return Eigen::Matrix3d::Identity() + std::sin(ang_norm) * k +
           (1.0 - std::cos(ang_norm)) * k * k;
  }
  return Eigen::Matrix3d::Identity();
}

/** @brief 角速度积分形式的 SO(3) 指数映射 */
inline Eigen::Matrix3d expMap(const Eigen::Vector3d & ang_vel, const double & dt)
{
  const double ang_vel_norm = ang_vel.norm();
  if (ang_vel_norm > 1e-7)
  {
    const Eigen::Vector3d r_axis = ang_vel / ang_vel_norm;
    Eigen::Matrix3d k;
    k << SKEW_SYM_MATRX(r_axis);
    const double r_ang = ang_vel_norm * dt;
    return Eigen::Matrix3d::Identity() + std::sin(r_ang) * k + (1.0 - std::cos(r_ang)) * k * k;
  }
  return Eigen::Matrix3d::Identity();
}

/** @brief SO(3) 对数映射：旋转矩阵 → 轴角向量 */
inline Eigen::Vector3d logMap(const Eigen::Matrix3d & r)
{
  const double theta = (r.trace() > 3.0 - 1e-6) ? 0.0 : std::acos(0.5 * (r.trace() - 1));
  const Eigen::Vector3d k(r(2, 1) - r(1, 2), r(0, 2) - r(2, 0), r(1, 0) - r(0, 1));
  return (std::abs(theta) < 0.001) ? (0.5 * k) : (0.5 * theta / std::sin(theta) * k);
}

/** @brief 向量的反对称矩阵 */
inline Eigen::Matrix3d hat(const Eigen::Vector3d & v)
{
  Eigen::Matrix3d omega;
  omega << 0, -v(2), v(1), v(2), 0, -v(0), -v(1), v(0), 0;
  return omega;
}

/** @brief 右雅可比 Jr(φ) */
inline Eigen::Matrix3d jr(Eigen::Vector3d vec)
{
  const double ang = vec.norm();
  if (ang < 1e-9)
  {
    return Eigen::Matrix3d::Identity();
  }
  vec /= ang;
  const double ra = std::sin(ang) / ang;
  return ra * Eigen::Matrix3d::Identity() + (1 - ra) * vec * vec.transpose() -
         (1 - std::cos(ang)) / ang * hat(vec);
}

/** @brief 右雅可比逆 Jr^{-1}(R) */
inline Eigen::Matrix3d jrInv(const Eigen::Matrix3d & rot_r)
{
  const Eigen::AngleAxisd rot_vec(rot_r);
  const Eigen::Vector3d axi = rot_vec.axis();
  const double ang = rot_vec.angle();
  if (ang < 1e-9)
  {
    return Eigen::Matrix3d::Identity();
  }
  const double ctt = ang / 2 / std::tan(ang / 2);
  return ctt * Eigen::Matrix3d::Identity() + (1 - ctt) * axi * axi.transpose() + ang / 2 * hat(axi);
}

#endif  // COMMON_SO3_HPP
