#include <cstdio>
#include <cstdlib>

#include "odometry/ekf_imu.hpp"

using namespace std;

ImuEkf::ImuEkf()
{
  reset();
}

void ImuEkf::reset()
{
  init_flag_ = false;
  init_num_ = 0;
  pcl_beg_time_ = 0.0;
  pcl_end_time_ = 0.0;
  last_pcl_end_time_ = -1.0;
  mean_acc_.setZero();
  mean_gyr_.setZero();
  angvel_last_.setZero();
  acc_s_last_.setZero();
  last_imu_.reset();
  imu_poses_.clear();
}

void ImuEkf::motionBlur(ImuState & xc,
                        pcl::PointCloud<PointType> & pcl_in,
                        std::deque<ImuSamplePtr> & imus)
{
  imus.push_front(last_imu_);

  if (last_pcl_end_time_ - pcl_beg_time_ > 0.01)
  {
    printf("%lf %lf\n", pcl_beg_time_, last_pcl_end_time_);
    printf("LiDAR time regress. Please check data\n");
    last_pcl_end_time_ = pcl_end_time_;
    return;
  }

  if (pcl_in.empty())
  {
    return;
  }

  imu_poses_.clear();

  Eigen::Vector3d acc_imu, angvel_avr, acc_avr, vel_imu(xc.v), pos_imu(xc.p);
  Eigen::Matrix3d r_imu(xc.R);
  Eigen::Matrix<double, kDim, kDim> f_x, cov_w;

  double dt = 0;
  for (auto it_imu = imus.begin(); it_imu != imus.end() - 1; it_imu++)
  {
    ImuSample & head = **(it_imu);
    ImuSample & tail = **(it_imu + 1);

    if (tail.t < last_pcl_end_time_)
    {
      continue;
    }

    angvel_avr << 0.5 * (head.gyr.x() + tail.gyr.x()), 0.5 * (head.gyr.y() + tail.gyr.y()),
      0.5 * (head.gyr.z() + tail.gyr.z());
    acc_avr << 0.5 * (head.acc.x() + tail.acc.x()), 0.5 * (head.acc.y() + tail.acc.y()),
      0.5 * (head.acc.z() + tail.acc.z());

    angvel_avr -= xc.bg;
    acc_avr = acc_avr * scale_gravity_ - xc.ba;
    acc_imu = r_imu * acc_avr + xc.g;

    double cur_time = head.t;
    if (cur_time < last_pcl_end_time_)
    {
      cur_time = last_pcl_end_time_;
    }
    dt = tail.t - cur_time;

    double offt = cur_time - pcl_beg_time_;
    imu_poses_.emplace_back(offt, r_imu, pos_imu, vel_imu, angvel_avr, acc_imu);

    Eigen::Matrix3d acc_avr_skew = hat(acc_avr);
    Eigen::Matrix3d exp_f = expMap(angvel_avr, dt);

    f_x.setIdentity();
    cov_w.setZero();

    f_x.block<3, 3>(0, 0) = expMap(angvel_avr, -dt);
    f_x.block<3, 3>(0, 9) = -i33 * dt;
    f_x.block<3, 3>(3, 6) = i33 * dt;
    f_x.block<3, 3>(6, 0) = -r_imu * acc_avr_skew * dt;
    f_x.block<3, 3>(6, 12) = -r_imu * dt;
    cov_w.block<3, 3>(0, 0).diagonal() = cov_gyr_ * dt * dt;
    cov_w.block<3, 3>(6, 6) = r_imu * cov_acc_.asDiagonal() * r_imu.transpose() * dt * dt;
    cov_w.block<3, 3>(9, 9).diagonal() = cov_bias_gyr_ * dt * dt;
    cov_w.block<3, 3>(12, 12).diagonal() = cov_bias_acc_ * dt * dt;

    xc.cov = f_x * xc.cov * f_x.transpose() + cov_w;
    pos_imu = pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt;
    vel_imu = vel_imu + acc_imu * dt;
    r_imu = r_imu * exp_f;
  }

  double imu_end_time = imus.back()->t;
  double note = pcl_end_time_ > imu_end_time ? 1.0 : -1.0;
  dt = note * (pcl_end_time_ - imu_end_time);
  xc.v = vel_imu + note * acc_imu * dt;
  xc.R = r_imu * expMap(note * angvel_avr, dt);
  xc.p = pos_imu + note * vel_imu * dt + note * 0.5 * acc_imu * dt * dt;
  xc.t = pcl_end_time_;

  ImuSamplePtr imu1(new ImuSample(*imus.front()));
  ImuSamplePtr imu2(new ImuSample(*imus.back()));
  imu1->t = last_pcl_end_time_;
  imu2->t = pcl_end_time_;
  last_imu_ = imus.back();
  last_pcl_end_time_ = pcl_end_time_;
  imus.front() = imu1;
  imus.back() = imu2;

  if (point_notime_)
  {
    return;
  }

  auto it_pcl = pcl_in.end() - 1;
  for (int i = imu_poses_.size() - 1; i >= 0; i--)
  {
    ImuState & head = imu_poses_[i];
    r_imu = head.R;
    acc_imu = head.ba;
    vel_imu = head.v;
    pos_imu = head.p;
    angvel_avr = head.bg;

    for (; it_pcl->curvature > head.t; it_pcl--)
    {
      dt = it_pcl->curvature - head.t;

      Eigen::Matrix3d r_i = r_imu * expMap(angvel_avr, dt);
      Eigen::Vector3d t_ei = pos_imu + vel_imu * dt + 0.5 * acc_imu * dt * dt - xc.p;

      Eigen::Vector3d p_i(it_pcl->x, it_pcl->y, it_pcl->z);
      Eigen::Vector3d p_compensate =
        lid_rot_to_imu_.transpose() *
        (xc.R.transpose() * (r_i * (lid_rot_to_imu_ * p_i + lid_offset_to_imu_) + t_ei) -
         lid_offset_to_imu_);

      it_pcl->x = p_compensate(0);
      it_pcl->y = p_compensate(1);
      it_pcl->z = p_compensate(2);
      if (it_pcl == pcl_in.begin())
      {
        break;
      }
    }
  }
}

void ImuEkf::imuInit(std::deque<ImuSamplePtr> & imus)
{
  Eigen::Vector3d cur_acc, cur_gyr;
  for (ImuSamplePtr imu : imus)
  {
    cur_acc = imu->acc;
    cur_gyr = imu->gyr;

    if (init_num_ != 0)
    {
      mean_acc_ += (cur_acc - mean_acc_) / init_num_;
      mean_gyr_ += (cur_gyr - mean_gyr_) / init_num_;
    }
    else
    {
      mean_acc_ = cur_acc;
      mean_gyr_ = cur_gyr;
      init_num_ = 1;
    }

    init_num_++;
  }

  last_imu_ = imus.back();
}

int ImuEkf::process(ImuState & x_curr_,
                    pcl::PointCloud<PointType> & pcl_in,
                    std::deque<ImuSamplePtr> & imus)
{
  if (!init_flag_)
  {
    imuInit(imus);
    if (mean_acc_.norm() < 2 && imu_topic_ == "/livox/imu")
    {
      scale_gravity_ = kGravity;
    }
    printf("scale_gravity_: %lf %lf %d\n", scale_gravity_, mean_acc_.norm(), init_num_);
    x_curr_.g = -mean_acc_ * scale_gravity_;
    if (init_num_ > min_init_num_)
    {
      init_flag_ = true;
    }
    last_pcl_end_time_ = pcl_end_time_;
    return 0;
  }

  if (last_pcl_end_time_ - pcl_beg_time_ > 0.01 || pcl_in.empty() || imus.empty())
  {
    motionBlur(x_curr_, pcl_in, imus);
    return 0;
  }

  motionBlur(x_curr_, pcl_in, imus);
  return 1;
}
