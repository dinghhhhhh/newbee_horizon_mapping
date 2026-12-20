/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include <livo_imu/imu_propagator.h>

// 静止初始化：假定开头机体不动。加速度均值的反方向是重力，模长用来做单位换算。
// 陀螺零偏这里写成 0，留给后续滤波估计。姿态保持单位阵，重力对齐在 LivMappingNode 里另做。

ImuPropagator::ImuPropagator() : eye3d_(M3D::Identity()),
                           zero3d_(0, 0, 0), b_first_frame_(true), imu_need_init_(true)
{
  init_iter_num_ = 1;
  cov_acc_ = V3D(0.1, 0.1, 0.1);
  cov_gyr_ = V3D(0.1, 0.1, 0.1);
  cov_bias_gyr_ = V3D(0.1, 0.1, 0.1);
  cov_bias_acc_ = V3D(0.1, 0.1, 0.1);
  cov_inv_expo_ = 0.2;
  mean_acc_ = V3D(0, 0, -1.0);
  mean_gyr_ = V3D(0, 0, 0);
  angvel_last_ = zero3d_;
  acc_s_last_ = zero3d_;
  lid_offset_to_imu_ = zero3d_;
  lid_rot_to_imu_ = eye3d_;
  last_imu_.reset(new sensor_msgs::msg::Imu());
  cur_pcl_un_.reset(new PointCloudXYZI());
}

ImuPropagator::~ImuPropagator() {}

void ImuPropagator::reset()
{
  ROS_WARN("Reset ImuPropagator");
  mean_acc_ = V3D(0, 0, -1.0);
  mean_gyr_ = V3D(0, 0, 0);
  angvel_last_ = zero3d_;
  imu_need_init_ = true;
  init_iter_num_ = 1;
  imu_pose_.clear();
  last_imu_.reset(new sensor_msgs::msg::Imu());
  cur_pcl_un_.reset(new PointCloudXYZI());
}

void ImuPropagator::disableImu()
{
  cout << "IMU Disabled !!!!!" << endl;
  imu_en_ = false;
  imu_need_init_ = false;
}

void ImuPropagator::disableGravityEst()
{
  cout << "Online Gravity Estimation Disabled !!!!!" << endl;
  gravity_est_en_ = false;
}

void ImuPropagator::disableBiasEst()
{
  cout << "Bias Estimation Disabled !!!!!" << endl;
  ba_bg_est_en_ = false;
}

void ImuPropagator::disableExposureEst()
{
  cout << "Online Time Offset Estimation Disabled !!!!!" << endl;
  exposure_estimate_en_ = false;
}

void ImuPropagator::setExtrinsic(const MD(4, 4) & T)
{
  lid_offset_to_imu_ = T.block<3, 1>(0, 3);
  lid_rot_to_imu_ = T.block<3, 3>(0, 0);
}

void ImuPropagator::setExtrinsic(const V3D &transl)
{
  lid_offset_to_imu_ = transl;
  lid_rot_to_imu_.setIdentity();
}

void ImuPropagator::setExtrinsic(const V3D &transl, const M3D &rot)
{
  lid_offset_to_imu_ = transl;
  lid_rot_to_imu_ = rot;
}

void ImuPropagator::setGyrCovScale(const V3D &scaler) { cov_gyr_ = scaler; }

void ImuPropagator::setAccCovScale(const V3D &scaler) { cov_acc_ = scaler; }

void ImuPropagator::setGyrBiasCov(const V3D &b_g) { cov_bias_gyr_ = b_g; }

void ImuPropagator::setInvExpoCov(const double &inv_expo) { cov_inv_expo_ = inv_expo; }

void ImuPropagator::setAccBiasCov(const V3D &b_a) { cov_bias_acc_ = b_a; }

void ImuPropagator::setImuInitFrameNum(const int &num) { max_ini_count_ = num; }

// 用本帧 IMU 递推加速度、角速度均值。协方差在线估计的代码已注释掉，噪声直接用 yaml。
void ImuPropagator::imuInit(const UpdateMeasurement &meas, FilterState &state_inout, int &N)
{
  ROS_INFO("IMU Initializing: %.1f %%", double(N) / max_ini_count_ * 100);
  V3D cur_acc, cur_gyr;

  if (b_first_frame_)
  {
    reset();
    N = 1;
    b_first_frame_ = false;
    const auto &imu_acc = meas.imu.front()->linear_acceleration;
    const auto &gyr_acc = meas.imu.front()->angular_velocity;
    mean_acc_ << imu_acc.x, imu_acc.y, imu_acc.z;
    mean_gyr_ << gyr_acc.x, gyr_acc.y, gyr_acc.z;
    // first_lidar_time = meas.lidar_frame_beg_time;
    // cout<<"init acc norm: "<<mean_acc.norm()<<endl;
  }

  for (const auto &imu : meas.imu)
  {
    const auto &imu_acc = imu->linear_acceleration;
    const auto &gyr_acc = imu->angular_velocity;
    cur_acc << imu_acc.x, imu_acc.y, imu_acc.z;
    cur_gyr << gyr_acc.x, gyr_acc.y, gyr_acc.z;

    mean_acc_ += (cur_acc - mean_acc_) / N;
    mean_gyr_ += (cur_gyr - mean_gyr_) / N;

    // cov_acc = cov_acc * (N - 1.0) / N + (cur_acc -
    // mean_acc).cwiseProduct(cur_acc - mean_acc) * (N - 1.0) / (N * N); cov_gyr
    // = cov_gyr * (N - 1.0) / N + (cur_gyr - mean_gyr).cwiseProduct(cur_gyr -
    // mean_gyr) * (N - 1.0) / (N * N);

    // cout<<"acc norm: "<<cur_acc.norm()<<" "<<mean_acc.norm()<<endl;

    N++;
  }
  imu_mean_acc_norm_ = mean_acc_.norm();
  // 重力方向取静止加计的反方向，模长固定为 G_m_s2。
  state_inout.gravity = -mean_acc_ / mean_acc_.norm() * G_m_s2;
  state_inout.rot_end = eye3d_; // 不在这里把重力转到 -Z，见 LivMappingNode::gravityAlignment
  state_inout.bias_g = zero3d_; // 不用 mean_gyr 当初值

  last_imu_ = meas.imu.back();
}

// 无 IMU 时的退化路径：匀速模型推进位姿和协方差，再用常角速度把点补到帧末。
void ImuPropagator::forwardWithoutImu(ScanMeasurement &meas, FilterState &state_inout, PointCloudXYZI &pcl_out)
{
  pcl_out = *(meas.lidar);
  // 按点时间排序，去畸变从帧末往回走时才能对上 IMU 间隔。
  const double &pcl_beg_time = meas.lidar_frame_beg_time;
  sort(pcl_out.points.begin(), pcl_out.points.end(), time_list);
  const double &pcl_end_time = pcl_beg_time + pcl_out.points.back().curvature / double(1000);
  meas.last_lio_update_time = pcl_end_time;
  const double &pcl_end_offset_time = pcl_out.points.back().curvature / double(1000);

  MD(DIM_STATE, DIM_STATE) f_x, cov_w;
  double dt = 0;

  if (b_first_frame_)
  {
    dt = 0.1;
    b_first_frame_ = false;
  }
  else { dt = pcl_beg_time - time_last_scan_; }

  time_last_scan_ = pcl_beg_time;
  // for (size_t i = 0; i < pcl_out->points.size(); i++) {
  //   if (dt < pcl_out->points[i].curvature) {
  //     dt = pcl_out->points[i].curvature;
  //   }
  // }
  // dt = dt / (double)1000;
  // std::cout << "dt:" << dt << std::endl;
  // double dt = pcl_out->points.back().curvature / double(1000);

  // 匀速模型下的协方差传播：姿态、位置随陀螺零偏和速度推进。
  // M3D acc_avr_skew;
  M3D exp_f = exp_so3(state_inout.bias_g, dt);

  f_x.setIdentity();
  cov_w.setZero();

  f_x.block<3, 3>(0, 0) = exp_so3(state_inout.bias_g, -dt);
  f_x.block<3, 3>(0, 10) = eye3d_ * dt;
  f_x.block<3, 3>(3, 7) = eye3d_ * dt;
  // f_x.block<3, 3>(6, 0)  = - r_imu * acc_avr_skew * dt;
  // f_x.block<3, 3>(6, 12) = - r_imu * dt;
  // f_x.block<3, 3>(6, 15) = Eye3d * dt;

  cov_w.block<3, 3>(10, 10).diagonal() = cov_gyr_ * dt * dt; // 匀速模型里角速度噪声
  cov_w.block<3, 3>(7, 7).diagonal() = cov_acc_ * dt * dt; // 匀速模型里速度噪声
  // cov_w.block<3, 3>(6, 6) =
  //     r_imu * cov_acc.asDiagonal() * r_imu.transpose() * dt * dt;
  // cov_w.block<3, 3>(9, 9).diagonal() =
  //     cov_bias_gyr * dt * dt; // 陀螺零偏协方差
  // cov_w.block<3, 3>(12, 12).diagonal() =
  //     cov_bias_acc * dt * dt; // 加计零偏协方差

  // std::cout << "before propagete:" << state_inout.cov_.diagonal().transpose()
  //           << std::endl;
  state_inout.cov = f_x * state_inout.cov * f_x.transpose() + cov_w;
  // std::cout << "cov_w:" << cov_w.diagonal().transpose() << std::endl;
  // std::cout << "after propagete:" << state_inout.cov_.diagonal().transpose()
  //           << std::endl;
  state_inout.rot_end = state_inout.rot_end * exp_f;
  state_inout.pos_end = state_inout.pos_end + state_inout.vel_end * dt;

  auto it_pcl = pcl_out.points.end() - 1;
  double dt_j = 0.0;
  for (; it_pcl != pcl_out.points.begin(); it_pcl--)
  {
    dt_j = pcl_end_offset_time - it_pcl->curvature / double(1000);
    M3D R_jk(exp_so3(state_inout.bias_g, -dt_j));
    V3D P_j(it_pcl->x, it_pcl->y, it_pcl->z);
    // 用常角速度和常速度把点补到帧末。
    V3D p_jk;
    p_jk = -state_inout.rot_end.transpose() * state_inout.vel_end * dt_j;

    V3D p_compensate = R_jk * P_j + p_jk;

    // 写回去畸变后的坐标。
    it_pcl->x = p_compensate(0);
    it_pcl->y = p_compensate(1);
    it_pcl->z = p_compensate(2);
  }
}


// 先把上一拍最后一个 IMU 接到本段开头。LIO 时传播到 lio_time 并去畸变；VIO 时只传播到 vio_time。
// Pose6D.offset_time 相对 last_prop_end_time_。LIVO 切点后，点的 curvature 也相对同一时刻。
void ImuPropagator::undistortPcl(ScanMeasurement &lidar_meas, FilterState &state_inout, PointCloudXYZI &pcl_out)
{
  double t0 = omp_get_wtime();
  pcl_out.clear();
  UpdateMeasurement &meas = lidar_meas.measures.back();
  // cout<<"meas.imu.size: "<<meas.imu.size()<<endl;
  auto v_imu = meas.imu;
  v_imu.push_front(last_imu_);
  const double &imu_beg_time = stamp_to_sec(v_imu.front()->header.stamp);
  const double &imu_end_time = stamp_to_sec(v_imu.back()->header.stamp);
  const double prop_beg_time = last_prop_end_time_;
  // printf("[ IMU ] undistort input size: %zu \n", lidar_meas.pcl_proc_cur->points.size());
  // printf("[ IMU ] IMU data sequence size: %zu \n", meas.imu.size());
  // printf("[ IMU ] lidar_scan_index_now: %d \n", lidar_meas.lidar_scan_index_now);

  // LIO 积到扫描（或切段）结束；VIO 积到图像时刻。
  const double prop_end_time = lidar_meas.lio_vio_flg == LIO ? meas.lio_time : meas.vio_time;

  // 旧实现按传播起止时间切点，当前切点已在 syncPackages 完成。
  // const double pcl_offset_time = (prop_end_time -
  // lidar_meas.lidar_frame_beg_time) * 1000.; // 相对扫描起点的偏移时间
  // auto pcl_it = lidar_meas.pcl_proc_cur->points.begin() +
  // lidar_meas.lidar_scan_index_now; auto pcl_it_end =
  // lidar_meas.lidar->points.end(); printf("[ IMU ] pcl_it->curvature: %lf
  // pcl_offset_time: %lf \n", pcl_it->curvature, pcl_offset_time); while
  // (pcl_it != pcl_it_end && pcl_it->curvature <= pcl_offset_time)
  // {
  //   pcl_wait_proc.push_back(*pcl_it);
  //   pcl_it++;
  //   lidar_meas.lidar_scan_index_now++;
  // }

  // cout<<"pcl_out.size(): "<<pcl_out.size()<<endl;
  // cout<<"pcl_offset_time:  "<<pcl_offset_time<<"pcl_it->curvature:
  // "<<pcl_it->curvature<<endl;
  // cout<<"lidar_meas.lidar_scan_index_now:"<<lidar_meas.lidar_scan_index_now<<endl;

  // printf("[ IMU ] last propagation end time: %lf \n", lidar_meas.last_lio_update_time);
  if (lidar_meas.lio_vio_flg == LIO)
  {
    pcl_wait_proc_.resize(lidar_meas.pcl_proc_cur->points.size());
    pcl_wait_proc_ = *(lidar_meas.pcl_proc_cur);
    lidar_meas.lidar_scan_index_now = 0;
    imu_pose_.push_back(set_pose6d(0.0, acc_s_last_, angvel_last_, state_inout.vel_end, state_inout.pos_end, state_inout.rot_end));
  }

  // printf("[ IMU ] pcl_wait_proc size: %zu \n", pcl_wait_proc.points.size());

  // sort(pcl_out.points.begin(), pcl_out.points.end(), time_list);
  // lidar_meas.debug_show();
  // cout<<"UndistortPcl [ IMU ]: Process lidar from "<<prop_beg_time<<" to
  // "<<prop_end_time<<", " \
  //          <<meas.imu.size()<<" imu msgs from "<<imu_beg_time<<" to
  //          "<<imu_end_time<<endl;
  // cout<<"[ IMU ]: point size: "<<lidar_meas.lidar->points.size()<<endl;

  // 从当前状态出发，按每个 IMU 间隔做前向传播。
  V3D acc_imu(acc_s_last_), angvel_avr(angvel_last_), acc_avr, vel_imu(state_inout.vel_end), pos_imu(state_inout.pos_end);
  // cout << "[ IMU ] input state: " << state_inout.vel_end.transpose() << " " << state_inout.pos_end.transpose() << endl;
  M3D r_imu(state_inout.rot_end);
  MD(DIM_STATE, DIM_STATE) f_x, cov_w;
  double dt, dt_all = 0.0;
  double offs_t;
  // double imu_time;
  double tau;
  if (!imu_time_init_)
  {
    // imu_time = stampToSec(v_imu.front()->header.stamp) - first_lidar_time;
    // tau = 1.0 / (0.25 * sin(2 * CV_PI * 0.5 * imu_time) + 0.75);
    tau = 1.0;
    imu_time_init_ = true;
  }
  else
  {
    tau = state_inout.inv_expo_time;
    // ROS_ERROR("tau: %.6f !!!!!!", tau);
  }
  // state_inout.cov_(6, 6) = 0.01;

  // ROS_ERROR("lidar_meas.lio_vio_flg");
  // cout<<"lidar_meas.lio_vio_flg: "<<lidar_meas.lio_vio_flg<<endl;
  switch (lidar_meas.lio_vio_flg)
  {
  case LIO:
  case VIO:
    dt = 0;
    for (int i = 0; i < v_imu.size() - 1; i++)
    {
      auto head = v_imu[i];
      auto tail = v_imu[i + 1];

      if (stamp_to_sec(tail->header.stamp) < prop_beg_time) continue;

      angvel_avr << 0.5 * (head->angular_velocity.x + tail->angular_velocity.x), 0.5 * (head->angular_velocity.y + tail->angular_velocity.y),
          0.5 * (head->angular_velocity.z + tail->angular_velocity.z);

      // angvel_avr<<tail->angular_velocity.x, tail->angular_velocity.y,
      // tail->angular_velocity.z;

      acc_avr << 0.5 * (head->linear_acceleration.x + tail->linear_acceleration.x), 0.5 * (head->linear_acceleration.y + tail->linear_acceleration.y),
          0.5 * (head->linear_acceleration.z + tail->linear_acceleration.z);

      // cout<<"angvel_avr: "<<angvel_avr.transpose()<<endl;
      // cout<<"acc_avr: "<<acc_avr.transpose()<<endl;

      // #ifdef DEBUG_PRINT
      fout_imu_ << setw(10) << stamp_to_sec(head->header.stamp) - first_lidar_time_ << " " << angvel_avr.transpose() << " " << acc_avr.transpose() << endl;
      // #endif

      // imu_time = stampToSec(head->header.stamp) - first_lidar_time;

      // 积分前减零偏。加速度先按静止均值缩放到 m/s^2。
      angvel_avr -= state_inout.bias_g;
      acc_avr = acc_avr * G_m_s2 / mean_acc_.norm() - state_inout.bias_a;

      // 第一段可能跨过上次传播结束时刻；最后一段截到 prop_end_time，不再额外外推。
      if (stamp_to_sec(head->header.stamp) < prop_beg_time)
      {
        dt = stamp_to_sec(tail->header.stamp) - last_prop_end_time_;
        offs_t = stamp_to_sec(tail->header.stamp) - prop_beg_time;
      }
      else if (i != v_imu.size() - 2)
      {
        dt = stamp_to_sec(tail->header.stamp) - stamp_to_sec(head->header.stamp);
        offs_t = stamp_to_sec(tail->header.stamp) - prop_beg_time;
      }
      else
      {
        dt = prop_end_time - stamp_to_sec(head->header.stamp);
        offs_t = prop_end_time - prop_beg_time;
      }

      dt_all += dt;
      // printf("[ LIO Propagation ] dt: %lf \n", dt);

      // 离散误差状态转移。下标：0 姿态，3 位置，6 曝光，7 速度，10 陀螺零偏，13 加计零偏，16 重力。
      M3D acc_avr_skew;
      M3D exp_f = exp_so3(angvel_avr, dt);
      acc_avr_skew << SKEW_SYM_MATRX(acc_avr);

      f_x.setIdentity();
      cov_w.setZero();

      f_x.block<3, 3>(0, 0) = exp_so3(angvel_avr, -dt);
      if (ba_bg_est_en_) f_x.block<3, 3>(0, 10) = -eye3d_ * dt;     // 姿态对陀螺零偏
      f_x.block<3, 3>(3, 7) = eye3d_ * dt;                          // 位置对速度
      f_x.block<3, 3>(7, 0) = -r_imu * acc_avr_skew * dt;           // 速度对姿态
      if (ba_bg_est_en_) f_x.block<3, 3>(7, 13) = -r_imu * dt;      // 速度对加计零偏
      if (gravity_est_en_) f_x.block<3, 3>(7, 16) = eye3d_ * dt;    // 速度对重力

      // tau = 1.0 / (0.25 * sin(2 * CV_PI * 0.5 * imu_time) + 0.75);
      // f_x(6,6) = 0.25 * 2 * CV_PI * 0.5 * cos(2 * CV_PI * 0.5 * imu_time) * (-tau*tau); f_x(18,18) = 0.00001;
      if (exposure_estimate_en_) cov_w(6, 6) = cov_inv_expo_ * dt * dt;
      cov_w.block<3, 3>(0, 0).diagonal() = cov_gyr_ * dt * dt;
      cov_w.block<3, 3>(7, 7) = r_imu * cov_acc_.asDiagonal() * r_imu.transpose() * dt * dt;
      cov_w.block<3, 3>(10, 10).diagonal() = cov_bias_gyr_ * dt * dt; // 陀螺零偏随机游走
      cov_w.block<3, 3>(13, 13).diagonal() = cov_bias_acc_ * dt * dt; // 加计零偏随机游走

      state_inout.cov = f_x * state_inout.cov * f_x.transpose() + cov_w;
      // state_inout.cov_.block<18,18>(0,0) = f_x.block<18,18>(0,0) *
      // state_inout.cov_.block<18,18>(0,0) * f_x.block<18,18>(0,0).transpose() +
      // cov_w.block<18,18>(0,0);

      // tau = tau + 0.25 * 2 * CV_PI * 0.5 * cos(2 * CV_PI * 0.5 * imu_time) *
      // (-tau*tau) * dt;

      // tau = 1.0 / (0.25 * sin(2 * CV_PI * 0.5 * imu_time) + 0.75);

      // 名义状态：姿态右乘 Exp(ω dt)，加速度转到世界系后加上重力，再积分速度和位置。
      r_imu = r_imu * exp_f;
      acc_imu = r_imu * acc_avr + state_inout.gravity;
      pos_imu = pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt;
      vel_imu = vel_imu + acc_imu * dt;

      angvel_last_ = angvel_avr;
      acc_s_last_ = acc_imu;

      // cout<<setw(20)<<"offset_t: "<<offs_t<<"stampToSec(tail->header.stamp):
      // "<<stampToSec(tail->header.stamp)<<endl; printf("[ LIO Propagation ]
      // offs_t: %lf \n", offs_t);
      imu_pose_.push_back(set_pose6d(offs_t, acc_imu, angvel_avr, vel_imu, pos_imu, r_imu));
    }

    // unbiased_gyr = V3D(IMUpose.back().gyr[0], IMUpose.back().gyr[1], IMUpose.back().gyr[2]);
    // cout<<"prop end - start: "<<prop_end_time - prop_beg_time<<" dt_all: "<<dt_all<<endl;
    lidar_meas.last_lio_update_time = prop_end_time;
    // dt = prop_end_time - imu_end_time;
    // printf("[ LIO Propagation ] dt: %lf \n", dt);
    break;
  }

  state_inout.vel_end = vel_imu;
  state_inout.rot_end = r_imu;
  state_inout.pos_end = pos_imu;
  state_inout.inv_expo_time = tau;

  // 旧实现会再外推到帧末。当前最后一段 IMU 已经截到 prop_end_time。
  // if (imu_end_time>prop_beg_time)
  // {
  //   double note = prop_end_time > imu_end_time ? 1.0 : -1.0;
  //   dt = note * (prop_end_time - imu_end_time);
  //   state_inout.vel_end = vel_imu + note * acc_imu * dt;
  //   state_inout.rot_end = r_imu * exp_so3(V3D(note * angvel_avr), dt);
  //   state_inout.pos_end = pos_imu + note * vel_imu * dt + note * 0.5 *
  //   acc_imu * dt * dt;
  // }
  // else
  // {
  //   double note = prop_end_time > prop_beg_time ? 1.0 : -1.0;
  //   dt = note * (prop_end_time - prop_beg_time);
  //   state_inout.vel_end = vel_imu + note * acc_imu * dt;
  //   state_inout.rot_end = r_imu * exp_so3(V3D(note * angvel_avr), dt);
  //   state_inout.pos_end = pos_imu + note * vel_imu * dt + note * 0.5 *
  //   acc_imu * dt * dt;
  // }

  // cout<<"[ Propagation ] output state: "<<state_inout.vel_end.transpose() <<
  // state_inout.pos_end.transpose()<<endl;

  last_imu_ = v_imu.back();
  last_prop_end_time_ = prop_end_time;

  double t1 = omp_get_wtime();

  // auto pos_liD_e = state_inout.pos_end + state_inout.rot_end *
  // Lid_offset_to_IMU; auto R_liD_e   = state_inout.rot_end * Lidar_R_to_IMU;

  // cout<<"[ IMU ]: vel "<<state_inout.vel_end.transpose()<<" pos
  // "<<state_inout.pos_end.transpose()<<"
  // ba"<<state_inout.bias_a.transpose()<<" bg
  // "<<state_inout.bias_g.transpose()<<endl; cout<<"propagated cov:
  // "<<state_inout.cov_.diagonal().transpose()<<endl;

  //   cout<<"UndistortPcl Time:";
  //   for (auto it = IMUpose.begin(); it != IMUpose.end(); ++it) {
  //     cout<<it->offset_time<<" ";
  //   }
  //   cout<<endl<<"UndistortPcl size:"<<IMUpose.size()<<endl;
  //   cout<<"Undistorted pcl_out.size: "<<pcl_out.size()
  //          <<"lidar_meas.size: "<<lidar_meas.lidar->points.size()<<endl;
  if (pcl_wait_proc_.points.size() < 1) return;

  // 从帧末往回走。点在时刻 i 的雷达系，先到 IMU 系，乘当时姿态到世界系，
  // 再减帧末 IMU 位置、转回帧末姿态，最后变回雷达系。VIO 段跳过这一步。
  if (lidar_meas.lio_vio_flg == LIO)
  {
    auto it_pcl = pcl_wait_proc_.points.end() - 1;
    M3D ext_r_ri(lid_rot_to_imu_.transpose() * state_inout.rot_end.transpose());
    V3D exr_r_ext_t(lid_rot_to_imu_.transpose() * lid_offset_to_imu_);
    for (auto it_kp = imu_pose_.end() - 1; it_kp != imu_pose_.begin(); it_kp--)
    {
      auto head = it_kp - 1;
      auto tail = it_kp;
      r_imu << MAT_FROM_ARRAY(head->rot);
      acc_imu << VEC_FROM_ARRAY(head->acc);
      // cout<<"head imu acc: "<<acc_imu.transpose()<<endl;
      vel_imu << VEC_FROM_ARRAY(head->vel);
      pos_imu << VEC_FROM_ARRAY(head->pos);
      angvel_avr << VEC_FROM_ARRAY(head->gyr);

      // printf("head->offset_time: %lf \n", head->offset_time);
      // printf("it_pcl->curvature: %lf pt dt: %lf \n", it_pcl->curvature,
      // it_pcl->curvature / double(1000) - head->offset_time);

      for (; it_pcl->curvature / double(1000) > head->offset_time; it_pcl--)
      {
        dt = it_pcl->curvature / double(1000) - head->offset_time;

        // 把该时刻的点变到传播结束时刻的雷达系。
        M3D r_i(r_imu * exp_so3(angvel_avr, dt));
        V3D t_ei(pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt - state_inout.pos_end);

        V3D p_i(it_pcl->x, it_pcl->y, it_pcl->z);
        // V3D p_compensate = Lid_rot_to_IMU.transpose() *
        // (state_inout.rot_end.transpose() * (r_i * (Lid_rot_to_IMU * p_i +
        // Lid_offset_to_IMU) + t_ei) - Lid_offset_to_IMU);
        // ext_r_ri = R_L^I^T R_end^T，exr_r_ext_t = R_L^I^T t_L^I，预先乘好以免每个点重复算。
        V3D p_compensate = (ext_r_ri * (r_i * (lid_rot_to_imu_ * p_i + lid_offset_to_imu_) + t_ei) - exr_r_ext_t);

        // 写回去畸变后的坐标。
        it_pcl->x = p_compensate(0);
        it_pcl->y = p_compensate(1);
        it_pcl->z = p_compensate(2);

        if (it_pcl == pcl_wait_proc_.points.begin()) break;
      }
    }
    pcl_out = pcl_wait_proc_;
    pcl_wait_proc_.clear();
    imu_pose_.clear();
  }
  // printf("[ IMU ] time forward: %lf, backward: %lf.\n", t1 - t0, omp_get_wtime() - t1);
}

// 初始化未完成时只累计 IMU 并返回，点云保持空。完成后才 undistortPcl。
void ImuPropagator::process(ScanMeasurement &lidar_meas, FilterState &stat, PointCloudXYZI::Ptr cur_pcl_un_)
{
  double t1, t2, t3;
  t1 = omp_get_wtime();
  ROS_ASSERT(lidar_meas.lidar != nullptr);
  if (!imu_en_)
  {
    forwardWithoutImu(lidar_meas, stat, * cur_pcl_un_);
    return;
  }

  UpdateMeasurement meas = lidar_meas.measures.back();

  if (imu_need_init_)
  {
    double pcl_end_time = lidar_meas.lio_vio_flg == LIO ? meas.lio_time : meas.vio_time;
    // lidar_meas.last_lio_update_time = pcl_end_time;

    if (meas.imu.empty()) { return; };
    // 初始化阶段累计 IMU，不去畸变。
    imuInit(meas, stat, init_iter_num_);

    imu_need_init_ = true;

    last_imu_ = meas.imu.back();

    if (init_iter_num_ > max_ini_count_)
    {
      // cov_acc *= pow(G_m_s2 / mean_acc.norm(), 2);
      imu_need_init_ = false;
      ROS_INFO("IMU Initials: Gravity: %.4f %.4f %.4f %.4f; acc covarience: "
               "%.8f %.8f %.8f; gry covarience: %.8f %.8f %.8f \n",
               stat.gravity[0], stat.gravity[1], stat.gravity[2], mean_acc_.norm(), cov_acc_[0], cov_acc_[1], cov_acc_[2], cov_gyr_[0], cov_gyr_[1],
               cov_gyr_[2]);
      ROS_INFO("IMU Initials: ba covarience: %.8f %.8f %.8f; bg covarience: "
               "%.8f %.8f %.8f",
               cov_bias_acc_[0], cov_bias_acc_[1], cov_bias_acc_[2], cov_bias_gyr_[0], cov_bias_gyr_[1], cov_bias_gyr_[2]);
      fout_imu_.open(DEBUG_FILE_DIR("imu.txt"), ios::out);
    }

    return;
  }

  undistortPcl(lidar_meas, stat, * cur_pcl_un_);
  // cout << "[ IMU ] undistorted point num: " << cur_pcl_un_->size() << endl;
}