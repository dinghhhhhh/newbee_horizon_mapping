/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef IMU_PROPAGATOR_H
#define IMU_PROPAGATOR_H

#include <Eigen/Eigen>
#include <livo_common/measurement.h>
#include <condition_variable>
#include <nav_msgs/msg/odometry.hpp>
#include <utils/so3_math.h>
#include <utils/types.h>
#include <fstream>
inline bool time_list(PointType &x, PointType &y) { return (x.curvature < y.curvature); }

// IMU 初始化、前向传播和运动去畸变。
// 本模块同时完成 EKF 预测：按 IMU 间隔推进 FilterState 的名义状态和 19 维协方差。
// LIO 段把点补偿到传播结束时刻的雷达系；VIO 段只传播状态，不去畸变点云。
class ImuPropagator
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  ImuPropagator();
  ~ImuPropagator();

  void reset();
  void reset(double start_timestamp, const sensor_msgs::msg::Imu::ConstSharedPtr &lastimu);
  void setExtrinsic(const V3D &transl, const M3D &rot);  // 雷达在 IMU 系下的平移和旋转
  void setExtrinsic(const V3D &transl);
  void setExtrinsic(const MD(4, 4) & T);
  void setGyrCovScale(const V3D &scaler);   // 陀螺测量噪声
  void setAccCovScale(const V3D &scaler);   // 加计测量噪声
  void setGyrBiasCov(const V3D &b_g);       // 陀螺零偏随机游走
  void setAccBiasCov(const V3D &b_a);       // 加计零偏随机游走
  void setInvExpoCov(const double &inv_expo);  // 曝光倒数过程噪声
  void setImuInitFrameNum(const int &num);     // 初始化需要累计的处理次数
  void disableImu();          // 关掉 IMU 后走匀速模型 forwardWithoutImu
  void disableGravityEst();   // 协方差传播时去掉重力块
  void disableBiasEst();      // 协方差传播时去掉零偏块
  void disableExposureEst();  // 协方差传播时不再给曝光倒数加过程噪声
  void process(ScanMeasurement &lidar_meas, FilterState &stat, PointCloudXYZI::Ptr cur_pcl_un_);
  void undistortPcl(ScanMeasurement &lidar_meas, FilterState &state_inout, PointCloudXYZI &pcl_out);

  ofstream fout_imu_;
  double imu_mean_acc_norm_; // 静止段加速度均值的模，用来把原始加速度缩放到 m/s^2
  V3D unbiased_gyr_;

  V3D cov_acc_;
  V3D cov_gyr_;
  V3D cov_bias_gyr_;
  V3D cov_bias_acc_;
  double cov_inv_expo_;
  double first_lidar_time_;
  bool imu_time_init_ = false;
  bool imu_need_init_ = true; // 为 true 时 process 只做 imuInit，不去畸变
  M3D eye3d_;
  V3D zero3d_;

private:
  void imuInit(const UpdateMeasurement &meas, FilterState &state, int &N);
  void forwardWithoutImu(ScanMeasurement &meas, FilterState &state_inout, PointCloudXYZI &pcl_out);
  PointCloudXYZI pcl_wait_proc_;
  sensor_msgs::msg::Imu::ConstSharedPtr last_imu_;
  PointCloudXYZI::Ptr cur_pcl_un_;
  vector<Pose6D> imu_pose_;          // 每个 IMU 间隔末尾的位姿，去畸变时按点时间回放
  M3D lid_rot_to_imu_;               // 雷达系到 IMU 系的旋转，静态外参
  V3D lid_offset_to_imu_;            // 雷达原点在 IMU 系下的平移
  V3D mean_acc_;
  V3D mean_gyr_;
  V3D angvel_last_;
  V3D acc_s_last_;
  double last_prop_end_time_;        // 上一次传播结束时刻，Pose6D.offset_time 相对它
  double time_last_scan_;
  int init_iter_num_ = 1, max_ini_count_ = 20; // 初始化累计 IMU 条数，默认 20，可由 imu.imu_int_frame 改
  bool b_first_frame_ = true;
  bool imu_en_ = true;
  bool gravity_est_en_ = true;
  bool ba_bg_est_en_ = true;
  bool exposure_estimate_en_ = true;
};
typedef std::shared_ptr<ImuPropagator> ImuPropagatorPtr;
#endif