#include <algorithm>
#include <cassert>
#include <cmath>
#include <iostream>

#include <omp.h>

#include "imu_process.hpp"
#include <lidar_undistort/lidar_undistort.h>

namespace {
bool timeList(PointType &x, PointType &y)
{
  return x.curvature < y.curvature;
}
}  // namespace

#define MAX_INI_COUNT (10)

ImuProcess::ImuProcess()
    : b_first_frame_(true), imu_need_init_(true), start_timestamp_(-1)
{
  init_iter_num_ = 1;
  q_ = processNoiseCov();
  cov_acc_       = V3D(0.1, 0.1, 0.1);
  cov_gyr_       = V3D(0.1, 0.1, 0.1);
  cov_bias_gyr_  = V3D(0.0001, 0.0001, 0.0001);
  cov_bias_acc_  = V3D(0.0001, 0.0001, 0.0001);
  mean_acc_      = V3D(0, 0, -1.0);
  mean_gyr_      = V3D(0, 0, 0);
  angvel_last_     = Zero3d;
  lidar_t_wrt_imu_ = Zero3d;
  lidar_r_wrt_imu_ = Eye3d;
  last_imu_.reset(new sensor_msgs::msg::Imu());
}

ImuProcess::~ImuProcess() {}

void ImuProcess::reset() 
{
  // ROS_WARN("reset ImuProcess");
  mean_acc_      = V3D(0, 0, -1.0);
  mean_gyr_      = V3D(0, 0, 0);
  angvel_last_       = Zero3d;
  imu_need_init_    = true;
  start_timestamp_  = -1;
  init_iter_num_     = 1;
  v_imu_.clear();
  imu_pose_.clear();
  last_imu_.reset(new sensor_msgs::msg::Imu());
  cur_pcl_un_.reset(new PointCloudXYZI());
}

void ImuProcess::setExtrinsic(const MD(4,4) &T)
{
  lidar_t_wrt_imu_ = T.block<3,1>(0,3);
  lidar_r_wrt_imu_ = T.block<3,3>(0,0);
}

void ImuProcess::setExtrinsic(const V3D &transl)
{
  lidar_t_wrt_imu_ = transl;
  lidar_r_wrt_imu_.setIdentity();
}

void ImuProcess::setExtrinsic(const V3D &transl, const M3D &rot)
{
  lidar_t_wrt_imu_ = transl;
  lidar_r_wrt_imu_ = rot;
}

void ImuProcess::setGyrCov(const V3D &scaler)
{
  cov_gyr_scale_ = scaler;
}

void ImuProcess::setAccCov(const V3D &scaler)
{
  cov_acc_scale_ = scaler;
}

void ImuProcess::setGyrBiasCov(const V3D &b_g)
{
  cov_bias_gyr_ = b_g;
}

void ImuProcess::setAccBiasCov(const V3D &b_a)
{
  cov_bias_acc_ = b_a;
}

// 假定开头静止。加速度均值的反方向是重力，陀螺均值是零偏。
// 重力写成 S2，模长固定为 G_m_s2。外参旋转和平移在这里写进状态，之后只在打开外参估计时被更新。
// 协方差里外参、零偏和重力给得比较小，位置、姿态、速度保持单位阵。
void ImuProcess::imuInit(const MeasureGroup &meas, esekfom::Esekf<StateIkfom, 12, InputIkfom> &kf_state, int &n)
{
  
  V3D cur_acc, cur_gyr;
  
  if (b_first_frame_)
  {
    reset();
    n = 1;
    b_first_frame_ = false;
    const auto &imu_acc = meas.imu_.front()->linear_acceleration;
    const auto &gyr_acc = meas.imu_.front()->angular_velocity;
    mean_acc_ << imu_acc.x, imu_acc.y, imu_acc.z;
    mean_gyr_ << gyr_acc.x, gyr_acc.y, gyr_acc.z;
    first_lidar_time_ = meas.lidar_beg_time_;
  }

  for (const auto &imu : meas.imu_)
  {
    const auto &imu_acc = imu->linear_acceleration;
    const auto &gyr_acc = imu->angular_velocity;
    cur_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    cur_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;

    mean_acc_      += (cur_acc - mean_acc_) / n;
    mean_gyr_      += (cur_gyr - mean_gyr_) / n;

    cov_acc_ = cov_acc_ * (n - 1.0) / n + (cur_acc - mean_acc_).cwiseProduct(cur_acc - mean_acc_) * (n - 1.0) / (n * n);
    cov_gyr_ = cov_gyr_ * (n - 1.0) / n + (cur_gyr - mean_gyr_).cwiseProduct(cur_gyr - mean_gyr_) * (n - 1.0) / (n * n);

    // cout<<"acc norm: "<<cur_acc.norm()<<" "<<mean_acc_.norm()<<endl;

    n ++;
  }
  StateIkfom init_state = kf_state.getX();
  init_state.grav_ = S2(- mean_acc_ / mean_acc_.norm() * G_m_s2);
  
  //state_inout.rot = Eye3d; // exp(mean_acc_.cross(V3D(0, 0, -1 / scale_gravity)));
  init_state.bg_  = mean_gyr_;
  init_state.offset_t_l_i_ = lidar_t_wrt_imu_;
  init_state.offset_r_l_i_ = lidar_r_wrt_imu_;
  kf_state.changeX(init_state);

  esekfom::Esekf<StateIkfom, 12, InputIkfom>::cov init_P = kf_state.getP();
  init_P.setIdentity();
  init_P(6,6) = init_P(7,7) = init_P(8,8) = 0.00001;
  init_P(9,9) = init_P(10,10) = init_P(11,11) = 0.00001;
  init_P(15,15) = init_P(16,16) = init_P(17,17) = 0.0001;
  init_P(18,18) = init_P(19,19) = init_P(20,20) = 0.001;
  init_P(21,21) = init_P(22,22) = 0.00001; 
  kf_state.changeP(init_P);
  last_imu_ = meas.imu_.back();

}

// 先把上一帧最后一个 IMU 接到本帧开头，避免两帧之间断一截。
// 相邻 IMU 取平均，按 dt 调用 kf_.predict，并把每个 IMU 时刻的位姿存进 imu_pose_。
// 点云按 curvature 从小到大排序后，从帧末往回找它所在的 IMU 区间，补偿到 pcl_end_time 的雷达系。
void ImuProcess::undistortPcl(const MeasureGroup &meas, esekfom::Esekf<StateIkfom, 12, InputIkfom> &kf_state, PointCloudXYZI &pcl_out)
{
  /*** add the imu of the last frame-tail to the of current frame-head ***/
  auto v_imu = meas.imu_;
  v_imu.push_front(last_imu_);
  const double &imu_beg_time = rclcpp::Time(v_imu.front()->header.stamp).seconds();
  const double &imu_end_time = rclcpp::Time(v_imu.back()->header.stamp).seconds();
  const double &pcl_beg_time = meas.lidar_beg_time_;
  const double &pcl_end_time = meas.lidar_end_time_;
  
  /*** sort point clouds by offset time ***/
  pcl_out = *(meas.lidar_);
  sort(pcl_out.points.begin(), pcl_out.points.end(), timeList);
  // cout<<"[ IMU process ]: process lidar from "<<pcl_beg_time<<" to "<<pcl_end_time<<", " \
  //          <<meas.imu_.size()<<" imu msgs from "<<imu_beg_time<<" to "<<imu_end_time<<endl;

  /*** Initialize IMU pose ***/
  StateIkfom imu_state = kf_state.getX();
  imu_pose_.clear();
  imu_pose_.push_back(set_pose6d(0.0, acc_s_last_, angvel_last_, imu_state.vel_, imu_state.pos_, imu_state.rot_.toRotationMatrix()));

  /*** forward propagation at each imu point ***/
  V3D angvel_avr, acc_avr, acc_imu, vel_imu, pos_imu;
  M3D R_imu;

  double dt = 0;

  InputIkfom in;
  for (auto it_imu = v_imu.begin(); it_imu < (v_imu.end() - 1); it_imu++)
  {
    auto &&head = *(it_imu);
    auto &&tail = *(it_imu + 1);

    double tail_stamp = rclcpp::Time(tail->header.stamp).seconds();
    double head_stamp = rclcpp::Time(head->header.stamp).seconds();

    if (tail_stamp < last_lidar_end_time_)    continue;
    
    angvel_avr<<0.5 * (head->angular_velocity.x + tail->angular_velocity.x),
                0.5 * (head->angular_velocity.y + tail->angular_velocity.y),
                0.5 * (head->angular_velocity.z + tail->angular_velocity.z);
    acc_avr   <<0.5 * (head->linear_acceleration.x + tail->linear_acceleration.x),
                0.5 * (head->linear_acceleration.y + tail->linear_acceleration.y),
                0.5 * (head->linear_acceleration.z + tail->linear_acceleration.z);

    // fout_imu_ << setw(10) << head->header.stamp.toSec() - first_lidar_time_ << " " << angvel_avr.transpose() << " " << acc_avr.transpose() << endl;

    // 驱动给的加速度单位不一定是 m/s^2。用静止时的均值把它缩放到重力大小。
    acc_avr     = acc_avr * G_m_s2 / mean_acc_.norm(); // - state_inout.ba;

    if(head_stamp < last_lidar_end_time_)
    {
      dt = tail_stamp - last_lidar_end_time_;
      // dt = tail->header.stamp.toSec() - pcl_beg_time;
    }
    else
    {
      dt = tail_stamp - head_stamp;
    }
    
    in.acc_ = acc_avr;
    in.gyro_ = angvel_avr;
    q_.block<3, 3>(0, 0).diagonal() = cov_gyr_;
    q_.block<3, 3>(3, 3).diagonal() = cov_acc_;
    q_.block<3, 3>(6, 6).diagonal() = cov_bias_gyr_;
    q_.block<3, 3>(9, 9).diagonal() = cov_bias_acc_;
    kf_state.predict(dt, q_, in);

    /* save the poses at each IMU measurements */
    imu_state = kf_state.getX();
    angvel_last_ = angvel_avr - imu_state.bg_;
    acc_s_last_  = imu_state.rot_ * (acc_avr - imu_state.ba_);
    for(int i=0; i<3; i++)
    {
      acc_s_last_[i] += imu_state.grav_[i];
    }
    double &&offs_t = tail_stamp - pcl_beg_time;
    imu_pose_.push_back(set_pose6d(offs_t, acc_s_last_, angvel_last_, imu_state.vel_, imu_state.pos_, imu_state.rot_.toRotationMatrix()));
  }

  /*** calculated the pos and attitude prediction at the frame-end ***/
  double note = pcl_end_time > imu_end_time ? 1.0 : -1.0;
  dt = note * (pcl_end_time - imu_end_time);
  kf_state.predict(dt, q_, in);
  
  imu_state = kf_state.getX();
  last_imu_ = meas.imu_.back();
  last_lidar_end_time_ = pcl_end_time;

  // 按 Pose6D 轨迹把点补偿到帧末雷达系。FAST-LIO 把间隔平均角速度、加速度写在区间末端。
  const M3D lidar_r_wrt_imu = imu_state.offset_r_l_i_.toRotationMatrix();
  const V3D lidar_t_wrt_imu = imu_state.offset_t_l_i_;
  const M3D rot_end = imu_state.rot_.toRotationMatrix();
  const V3D pos_end = imu_state.pos_;
  undistortToScanEnd(pcl_out, imu_pose_, lidar_r_wrt_imu, lidar_t_wrt_imu, rot_end, pos_end, ImuRateSource::IntervalTail);
}

// 前 MAX_INI_COUNT 次只做初始化并直接返回，点云不去畸变。
// 初始化结束后，加速度协方差乘上单位换算的平方，再换成 yaml 里的标量噪声。
void ImuProcess::process(const MeasureGroup &meas,  esekfom::Esekf<StateIkfom, 12, InputIkfom> &kf_state, PointCloudXYZI::Ptr pcl_un)
{
  double t1,t2,t3;
  t1 = omp_get_wtime();

  if(meas.imu_.empty()) {return;};
  assert(meas.lidar_ != nullptr);

  if (imu_need_init_)
  {
    /// The very first lidar frame
    imuInit(meas, kf_state, init_iter_num_);

    imu_need_init_ = true;
    
    last_imu_   = meas.imu_.back();

    StateIkfom imu_state = kf_state.getX();
    if (init_iter_num_ > MAX_INI_COUNT)
    {
      cov_acc_ *= pow(G_m_s2 / mean_acc_.norm(), 2);
      imu_need_init_ = false;

      cov_acc_ = cov_acc_scale_;
      cov_gyr_ = cov_gyr_scale_;
      std::cout << "IMU Initial Done" << std::endl;
      // ROS_INFO("IMU Initial Done: Gravity: %.4f %.4f %.4f %.4f; state.bias_g_: %.4f %.4f %.4f; acc covarience: %.8f %.8f %.8f; gry covarience: %.8f %.8f %.8f",\
      //          imu_state.grav_[0], imu_state.grav_[1], imu_state.grav_[2], mean_acc_.norm(), cov_bias_gyr_[0], cov_bias_gyr_[1], cov_bias_gyr_[2], cov_acc_[0], cov_acc_[1], cov_acc_[2], cov_gyr_[0], cov_gyr_[1], cov_gyr_[2]);
      fout_imu_.open(DEBUG_FILE_DIR("imu.txt"),ios::out);
    }

    return;
  }

  undistortPcl(meas, kf_state, *pcl_un);

  t2 = omp_get_wtime();
  t3 = omp_get_wtime();
  
  // cout<<"[ IMU process ]: Time: "<<t3 - t1<<endl;
}
