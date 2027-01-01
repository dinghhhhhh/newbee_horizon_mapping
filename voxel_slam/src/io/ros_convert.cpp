#include "io/ros_convert.hpp"

#include <Eigen/Geometry>

#include <rclcpp/time.hpp>

namespace
{
builtin_interfaces::msg::Time toStamp(double stamp_sec)
{
  return rclcpp::Time(static_cast<int64_t>(stamp_sec * 1e9));
}

geometry_msgs::msg::Quaternion toQuaternion(const Eigen::Matrix3d & rot)
{
  const Eigen::Quaterniond q(rot);
  geometry_msgs::msg::Quaternion out;
  out.w = q.w();
  out.x = q.x();
  out.y = q.y();
  out.z = q.z();
  return out;
}

// ROS Pose 协方差顺序是 x y z roll pitch yaw；ImuState 是 rot pos vel bg ba。
void fillPoseCovariance(const Eigen::Matrix<double, kDim, kDim> & cov, std::array<double, 36> & out)
{
  out.fill(0.0);
  for (int i = 0; i < 3; ++i)
  {
    for (int j = 0; j < 3; ++j)
    {
      out[i * 6 + j] = cov(3 + i, 3 + j);
      out[i * 6 + (j + 3)] = cov(3 + i, j);
      out[(i + 3) * 6 + j] = cov(i, 3 + j);
      out[(i + 3) * 6 + (j + 3)] = cov(i, j);
    }
  }
}

void fillTwistCovariance(const ImuState & state, std::array<double, 36> & out)
{
  out.fill(0.0);
  const Eigen::Matrix3d cov_v_world = state.cov.block<3, 3>(6, 6);
  const Eigen::Matrix3d cov_v_body = state.R.transpose() * cov_v_world * state.R;
  for (int i = 0; i < 3; ++i)
  {
    for (int j = 0; j < 3; ++j)
    {
      out[i * 6 + j] = cov_v_body(i, j);
    }
  }
}

uint8_t diagnosticLevel(SlamStatus status)
{
  switch (status)
  {
    case SlamStatus::Tracking:
    case SlamStatus::Finishing:
      return diagnostic_msgs::msg::DiagnosticStatus::OK;
    case SlamStatus::Init:
    case SlamStatus::Degraded:
      return diagnostic_msgs::msg::DiagnosticStatus::WARN;
    case SlamStatus::Reset:
      return diagnostic_msgs::msg::DiagnosticStatus::ERROR;
  }
  return diagnostic_msgs::msg::DiagnosticStatus::WARN;
}

const char * diagnosticMessage(SlamStatus status)
{
  switch (status)
  {
    case SlamStatus::Init:
      return "initializing";
    case SlamStatus::Tracking:
      return "tracking";
    case SlamStatus::Degraded:
      return "degraded";
    case SlamStatus::Reset:
      return "reset";
    case SlamStatus::Finishing:
      return "finishing";
  }
  return "unknown";
}
}  // namespace

geometry_msgs::msg::PoseStamped toPoseStamped(const ImuState & state)
{
  geometry_msgs::msg::PoseStamped pose;
  pose.header.stamp = toStamp(state.t);
  pose.header.frame_id = "camera_init";
  pose.pose.position.x = state.p.x();
  pose.pose.position.y = state.p.y();
  pose.pose.position.z = state.p.z();
  pose.pose.orientation = toQuaternion(state.R);
  return pose;
}

nav_msgs::msg::Odometry toOdometry(const ImuState & state)
{
  nav_msgs::msg::Odometry msg;
  msg.header.stamp = toStamp(state.t);
  msg.header.frame_id = "camera_init";
  msg.child_frame_id = "aft_mapped";
  msg.pose.pose.position.x = state.p.x();
  msg.pose.pose.position.y = state.p.y();
  msg.pose.pose.position.z = state.p.z();
  msg.pose.pose.orientation = toQuaternion(state.R);
  fillPoseCovariance(state.cov, msg.pose.covariance);

  // ImuState::v 在世界系，Odometry twist 按 child_frame_id 表达。
  const Eigen::Vector3d v_body = state.R.transpose() * state.v;
  msg.twist.twist.linear.x = v_body.x();
  msg.twist.twist.linear.y = v_body.y();
  msg.twist.twist.linear.z = v_body.z();
  fillTwistCovariance(state, msg.twist.covariance);
  return msg;
}

void appendPathPose(nav_msgs::msg::Path & path, const ImuState & state)
{
  path.header.stamp = toStamp(state.t);
  path.header.frame_id = "camera_init";
  path.poses.push_back(toPoseStamped(state));
}

nav_msgs::msg::Path toPath(const std::vector<ImuState> & states)
{
  nav_msgs::msg::Path path;
  path.header.frame_id = "camera_init";
  for (const ImuState & state : states)
  {
    appendPathPose(path, state);
  }
  return path;
}

diagnostic_msgs::msg::DiagnosticArray toDiagnostic(SlamStatus status,
                                                   const std::string & message,
                                                   double stamp_sec)
{
  diagnostic_msgs::msg::DiagnosticArray array;
  array.header.stamp = toStamp(stamp_sec);
  diagnostic_msgs::msg::DiagnosticStatus item;
  item.level = diagnosticLevel(status);
  item.name = "voxel_slam";
  item.hardware_id = "mid360";
  item.message = message.empty() ? diagnosticMessage(status) : message;
  array.status.push_back(item);
  return array;
}
