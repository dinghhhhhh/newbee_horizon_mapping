/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef FILTER_STATE_H
#define FILTER_STATE_H

#include <livo_common/covariance_point.h>

// 误差状态 19 维：姿态 3、位置 3、曝光倒数 1、速度 3、陀螺零偏 3、加计零偏 3、重力 3。
// 姿态用旋转矩阵表示，更新时右乘 Exp(δθ)。
#define DIM_STATE (19)
#define INIT_COV (0.01)

// IMU 名义状态。位姿是扫描结束（或图像）时刻的 IMU 在世界系下的姿态和平移。
// 误差状态排列：0:3 姿态，3:6 位置，6 曝光倒数，7:10 速度，10:13 陀螺零偏，13:16 加计零偏，16:19 重力。
struct FilterState
{
  FilterState()
  {
    this->rot_end = M3D::Identity();
    this->pos_end = V3D::Zero();
    this->vel_end = V3D::Zero();
    this->bias_g = V3D::Zero();
    this->bias_a = V3D::Zero();
    this->gravity = V3D::Zero();
    this->inv_expo_time = 1.0;
    this->cov = MD(DIM_STATE, DIM_STATE)::Identity() * INIT_COV;
    this->cov(6, 6) = 0.00001;                       // 曝光倒数初始不确定度很小
    this->cov.block<9, 9>(10, 10) = MD(9, 9)::Identity() * 0.00001; // 零偏和重力
  };

  FilterState(const FilterState &b)
  {
    this->rot_end = b.rot_end;
    this->pos_end = b.pos_end;
    this->vel_end = b.vel_end;
    this->bias_g = b.bias_g;
    this->bias_a = b.bias_a;
    this->gravity = b.gravity;
    this->inv_expo_time = b.inv_expo_time;
    this->cov = b.cov;
  };

  FilterState &operator=(const FilterState &b)
  {
    this->rot_end = b.rot_end;
    this->pos_end = b.pos_end;
    this->vel_end = b.vel_end;
    this->bias_g = b.bias_g;
    this->bias_a = b.bias_a;
    this->gravity = b.gravity;
    this->inv_expo_time = b.inv_expo_time;
    this->cov = b.cov;
    return *this;
  };

  // 误差状态右乘到名义状态。姿态：R ← R Exp(δθ)，其余分量直接相加。
  FilterState operator+(const Matrix<double, DIM_STATE, 1> &state_add)
  {
    FilterState a;
    a.rot_end = this->rot_end * exp_so3(state_add(0, 0), state_add(1, 0), state_add(2, 0));
    a.pos_end = this->pos_end + state_add.block<3, 1>(3, 0);
    a.inv_expo_time = this->inv_expo_time + state_add(6, 0);
    a.vel_end = this->vel_end + state_add.block<3, 1>(7, 0);
    a.bias_g = this->bias_g + state_add.block<3, 1>(10, 0);
    a.bias_a = this->bias_a + state_add.block<3, 1>(13, 0);
    a.gravity = this->gravity + state_add.block<3, 1>(16, 0);

    a.cov = this->cov;
    return a;
  };

  FilterState &operator+=(const Matrix<double, DIM_STATE, 1> &state_add)
  {
    this->rot_end = this->rot_end * exp_so3(state_add(0, 0), state_add(1, 0), state_add(2, 0));
    this->pos_end += state_add.block<3, 1>(3, 0);
    this->inv_expo_time += state_add(6, 0);
    this->vel_end += state_add.block<3, 1>(7, 0);
    this->bias_g += state_add.block<3, 1>(10, 0);
    this->bias_a += state_add.block<3, 1>(13, 0);
    this->gravity += state_add.block<3, 1>(16, 0);
    return *this;
  };

  // 名义状态之差，得到 19 维误差。姿态取 Log(R_b^T R_a)。
  Matrix<double, DIM_STATE, 1> operator-(const FilterState &b)
  {
    Matrix<double, DIM_STATE, 1> a;
    M3D rotd(b.rot_end.transpose() * this->rot_end);
    a.block<3, 1>(0, 0) = log_so3(rotd);
    a.block<3, 1>(3, 0) = this->pos_end - b.pos_end;
    a(6, 0) = this->inv_expo_time - b.inv_expo_time;
    a.block<3, 1>(7, 0) = this->vel_end - b.vel_end;
    a.block<3, 1>(10, 0) = this->bias_g - b.bias_g;
    a.block<3, 1>(13, 0) = this->bias_a - b.bias_a;
    a.block<3, 1>(16, 0) = this->gravity - b.gravity;
    return a;
  };

  // 只清位姿和速度，零偏、重力、曝光和协方差保持不变。
  void resetPose()
  {
    this->rot_end = M3D::Identity();
    this->pos_end = V3D::Zero();
    this->vel_end = V3D::Zero();
  }

  M3D rot_end;                              // 当前更新时刻 IMU 姿态，世界系 ← IMU 系
  V3D pos_end;                              // 当前更新时刻 IMU 位置，世界系
  V3D vel_end;                              // IMU 速度，世界系
  double inv_expo_time;                     // 曝光时间倒数。光度残差里乘到当前图像灰度上
  V3D bias_g;                               // 陀螺零偏
  V3D bias_a;                               // 加计零偏
  V3D gravity;                              // 重力加速度，世界系，初始化后模长约 9.81
  Matrix<double, DIM_STATE, DIM_STATE> cov; // 19×19 误差状态协方差
};

#endif
