/**
 * @file imu_sample.hpp
 * @brief 算法侧 IMU 样本，与 ROS 消息解耦
 */

#ifndef COMMON_IMU_SAMPLE_HPP
#define COMMON_IMU_SAMPLE_HPP

#include <memory>

#include <Eigen/Core>

/** @brief 一帧 IMU：时间（秒）、加速度、角速度 */
struct ImuSample
{
  double t = 0.0;
  Eigen::Vector3d acc = Eigen::Vector3d::Zero();
  Eigen::Vector3d gyr = Eigen::Vector3d::Zero();
};

using ImuSamplePtr = std::shared_ptr<ImuSample>;

#endif  // COMMON_IMU_SAMPLE_HPP
