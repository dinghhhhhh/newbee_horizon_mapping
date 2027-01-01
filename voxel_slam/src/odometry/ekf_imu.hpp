/**
 * @file ekf_imu.hpp
 * @brief IMU 扩展卡尔曼滤波与点云运动补偿
 */

#ifndef ODOMETRY_EKF_IMU_HPP
#define ODOMETRY_EKF_IMU_HPP

#include <deque>
#include <string>
#include <vector>

#include "common/imu_sample.hpp"
#include "common/imu_state.hpp"
#include "common/point_cluster.hpp"
#include "common/point_types.hpp"
#include "common/so3.hpp"
#include "common/voxel_downsample.hpp"
#include "common/voxel_index.hpp"

/**
 * @class ImuEkf
 * @brief IMU 传播与激光点运动去畸变
 */
class ImuEkf
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  bool init_flag_;
  double pcl_beg_time_, pcl_end_time_, last_pcl_end_time_;
  int init_num_;
  Eigen::Vector3d mean_acc_, mean_gyr_;
  ImuSamplePtr last_imu_;
  int min_init_num_ = 30;
  Eigen::Vector3d angvel_last_, acc_s_last_;

  Eigen::Vector3d cov_acc_, cov_gyr_;
  Eigen::Vector3d cov_bias_gyr_, cov_bias_acc_;

  Eigen::Matrix3d lid_rot_to_imu_;
  Eigen::Vector3d lid_offset_to_imu_;

  double scale_gravity_ = 1.0;
  std::vector<ImuState> imu_poses_;
  std::string imu_topic_ = "/livox/imu";

  int point_notime_ = 0;

  ImuEkf();

  /** @brief 清掉初始化标志与上一帧时间，供 systemReset 后重新冷启动 */
  void reset();

  void motionBlur(ImuState & xc,
                  pcl::PointCloud<PointType> & pcl_in,
                  std::deque<ImuSamplePtr> & imus);
  void imuInit(std::deque<ImuSamplePtr> & imus);
  int process(ImuState & x_curr_,
              pcl::PointCloud<PointType> & pcl_in,
              std::deque<ImuSamplePtr> & imus);
};

#endif  // ODOMETRY_EKF_IMU_HPP
