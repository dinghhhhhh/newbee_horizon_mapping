#ifndef IMU_PROCESS_HPP
#define IMU_PROCESS_HPP

#include <deque>
#include <fstream>
#include <vector>

#include "common_define.h"
#include "use_ikfom.hpp"

// 静止初始化重力、陀螺零偏，然后每帧前向积分 IMU，再把点补偿到帧末时刻。
// 补偿后的点仍在雷达坐标系，只是去掉了扫描过程中的运动。
class ImuProcess
{
 public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  ImuProcess();
  ~ImuProcess();

  void reset();
  void reset(double start_timestamp, const sensor_msgs::msg::Imu::ConstSharedPtr &lastimu);
  void setExtrinsic(const V3D &transl, const M3D &rot);
  void setExtrinsic(const V3D &transl);
  void setExtrinsic(const MD(4,4) &T);
  void setGyrCov(const V3D &scaler);
  void setAccCov(const V3D &scaler);
  void setGyrBiasCov(const V3D &b_g);
  void setAccBiasCov(const V3D &b_a);
  Eigen::Matrix<double, 12, 12> q_;
  void process(const MeasureGroup &meas, esekfom::Esekf<StateIkfom, 12, InputIkfom> &kf_state, PointCloudXYZI::Ptr pcl_un);

  ofstream fout_imu_;
  V3D cov_acc_;
  V3D cov_gyr_;
  V3D cov_acc_scale_;
  V3D cov_gyr_scale_;
  V3D cov_bias_gyr_;
  V3D cov_bias_acc_;
  double first_lidar_time_;

 private:
  void imuInit(const MeasureGroup &meas, esekfom::Esekf<StateIkfom, 12, InputIkfom> &kf_state, int &n);
  void undistortPcl(const MeasureGroup &meas, esekfom::Esekf<StateIkfom, 12, InputIkfom> &kf_state, PointCloudXYZI &pcl_in_out);

  PointCloudXYZI::Ptr cur_pcl_un_;
  sensor_msgs::msg::Imu::ConstSharedPtr last_imu_;
  deque<sensor_msgs::msg::Imu::ConstSharedPtr> v_imu_;
  vector<Pose6D> imu_pose_;
  vector<M3D> v_rot_pcl_;
  M3D lidar_r_wrt_imu_;
  V3D lidar_t_wrt_imu_;
  V3D mean_acc_;
  V3D mean_gyr_;
  V3D angvel_last_;
  V3D acc_s_last_;
  double start_timestamp_;
  double last_lidar_end_time_;
  int init_iter_num_ = 1;
  bool b_first_frame_ = true;
  bool imu_need_init_ = true;
};

#endif
