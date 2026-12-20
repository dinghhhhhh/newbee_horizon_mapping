#ifndef UTILS_ROS_TIME_H
#define UTILS_ROS_TIME_H

#include <cmath>
#include <cstdint>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/quaternion.hpp>
#include <rclcpp/rclcpp.hpp>
#include <tf2/LinearMath/Quaternion.h>

inline double stamp_to_sec(const builtin_interfaces::msg::Time &stamp)
{
  return static_cast<double>(stamp.sec) + 1e-9 * static_cast<double>(stamp.nanosec);
}

inline builtin_interfaces::msg::Time sec_to_stamp(double seconds)
{
  builtin_interfaces::msg::Time stamp;
  if (seconds < 0.0) { seconds = 0.0; }
  stamp.sec = static_cast<int32_t>(std::floor(seconds));
  stamp.nanosec = static_cast<uint32_t>(std::llround((seconds - static_cast<double>(stamp.sec)) * 1e9));
  if (stamp.nanosec >= 1000000000u)
  {
    stamp.sec += 1;
    stamp.nanosec -= 1000000000u;
  }
  return stamp;
}

inline rclcpp::Time stamp_to_ros_time(double timestamp)
{
  int32_t sec = static_cast<int32_t>(std::floor(timestamp));
  auto nanosec = static_cast<uint32_t>((timestamp - std::floor(timestamp)) * 1e9);
  return rclcpp::Time(sec, nanosec);
}

inline builtin_interfaces::msg::Time now_stamp(const rclcpp::Node &node)
{
  return node.get_clock()->now();
}

inline geometry_msgs::msg::Quaternion quaternion_from_rpy(double roll, double pitch, double yaw)
{
  tf2::Quaternion q;
  q.setRPY(roll, pitch, yaw);
  geometry_msgs::msg::Quaternion msg;
  msg.x = q.x();
  msg.y = q.y();
  msg.z = q.z();
  msg.w = q.w();
  return msg;
}

#endif  // UTILS_ROS_TIME_H
