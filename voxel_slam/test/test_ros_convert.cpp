#include <cmath>
#include <vector>

#include <gtest/gtest.h>
#include <rclcpp/time.hpp>

#include "common/imu_state.hpp"
#include "io/ros_convert.hpp"
#include "common/slam_status.hpp"

namespace
{
ImuState makeState()
{
  ImuState state;
  state.t = 12.5;
  state.R = Eigen::AngleAxisd(M_PI / 2.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  state.p << 1.0, 2.0, 3.0;
  state.v << 0.0, 4.0, 0.0;
  state.cov.setIdentity();
  state.cov(0, 0) = 0.11;  // rot x
  state.cov(3, 3) = 0.22;  // pos x
  state.cov(6, 6) = 0.33;  // vel x
  return state;
}
}  // namespace

TEST(RosConvert, OdometryUsesScanStampAndCameraInitFrames)
{
  const ImuState state = makeState();
  const auto msg = toOdometry(state);

  EXPECT_EQ(msg.header.frame_id, "camera_init");
  EXPECT_EQ(msg.child_frame_id, "aft_mapped");
  EXPECT_NEAR(rclcpp::Time(msg.header.stamp).seconds(), 12.5, 1e-9);
  EXPECT_DOUBLE_EQ(msg.pose.pose.position.x, 1.0);
  EXPECT_DOUBLE_EQ(msg.pose.pose.position.y, 2.0);
  EXPECT_DOUBLE_EQ(msg.pose.pose.position.z, 3.0);
}

TEST(RosConvert, OdometryTwistIsExpressedInBodyFrame)
{
  const ImuState state = makeState();
  const auto msg = toOdometry(state);

  // 世界系速度 (0, 4, 0)，绕 Z 转 90 度后体轴 x 向前，体轴速度应为 (4, 0, 0)。
  EXPECT_NEAR(msg.twist.twist.linear.x, 4.0, 1e-9);
  EXPECT_NEAR(msg.twist.twist.linear.y, 0.0, 1e-9);
  EXPECT_NEAR(msg.twist.twist.linear.z, 0.0, 1e-9);
}

TEST(RosConvert, OdometryPoseCovarianceFollowsRosXyzThenRpyOrder)
{
  const ImuState state = makeState();
  const auto msg = toOdometry(state);

  EXPECT_DOUBLE_EQ(msg.pose.covariance[0], 0.22);   // x
  EXPECT_DOUBLE_EQ(msg.pose.covariance[21], 0.11);  // rot x
}

TEST(RosConvert, PathAppendsPoseWithSameStamp)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "camera_init";
  appendPathPose(path, makeState());

  ASSERT_EQ(path.poses.size(), 1u);
  EXPECT_EQ(path.poses.front().header.frame_id, "camera_init");
  EXPECT_NEAR(rclcpp::Time(path.header.stamp).seconds(), 12.5, 1e-9);
  EXPECT_DOUBLE_EQ(path.poses.front().pose.position.x, 1.0);
}

TEST(RosConvert, DiagnosticsReportsTrackingState)
{
  const auto msg = toDiagnostic(SlamStatus::Tracking, "lio ok", 12.5);
  ASSERT_EQ(msg.status.size(), 1u);
  EXPECT_EQ(msg.status.front().name, "voxel_slam");
  EXPECT_EQ(msg.status.front().hardware_id, "mid360");
  EXPECT_EQ(msg.status.front().message, "lio ok");
  EXPECT_EQ(msg.status.front().level, diagnostic_msgs::msg::DiagnosticStatus::OK);
}

TEST(RosConvert, DiagnosticsMarksDegradedAsWarn)
{
  const auto msg = toDiagnostic(SlamStatus::Degraded, "lio degrade", 1.0);
  ASSERT_EQ(msg.status.size(), 1u);
  EXPECT_EQ(msg.status.front().level, diagnostic_msgs::msg::DiagnosticStatus::WARN);
}
