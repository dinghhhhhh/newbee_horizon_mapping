/**
 * @file scan_pose.hpp
 * @brief 回环用扫描位姿节点
 */

#ifndef LOOP_CLOSURE_SCAN_POSE_HPP
#define LOOP_CLOSURE_SCAN_POSE_HPP

#include <memory>
#include <vector>

#include <gtsam/geometry/Pose3.h>

#include "point_with_variance.hpp"
#include "tools.hpp"

struct ScanPose
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  ImuState x;
  PVecPtr pvec;
  Eigen::Matrix<double, 6, 1> v6;

  ScanPose(ImuState & x_in, PVecPtr pvec_in)
  : x(x_in),
    pvec(pvec_in)
  {
    v6.setZero();
  }

  void update(ImuState dx)
  {
    x.v = dx.R * x.v;
    x.p = dx.R * x.p + dx.p;
    x.R = dx.R * x.R;
  }

  void setState(const gtsam::Pose3 & pose)
  {
    Eigen::Matrix3d rot = pose.rotation().matrix();
    rot = rot * x.R.transpose();
    x.R = pose.rotation().matrix();
    x.p = pose.translation();
    x.v = rot * x.v;
  }
};

using ScanPosePtr = std::unique_ptr<ScanPose>;
using ScanPoseList = std::vector<ScanPosePtr>;

#endif  // LOOP_CLOSURE_SCAN_POSE_HPP
