/**
 * @file ros_convert.hpp
 * @brief 把算法状态转换成 nav_msgs / diagnostic_msgs
 */

#ifndef IO_ROS_CONVERT_HPP
#define IO_ROS_CONVERT_HPP

#include <string>
#include <vector>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>

#include "common/imu_state.hpp"
#include "common/slam_status.hpp"

nav_msgs::msg::Odometry toOdometry(const ImuState & state);
geometry_msgs::msg::PoseStamped toPoseStamped(const ImuState & state);
void appendPathPose(nav_msgs::msg::Path & path, const ImuState & state);
nav_msgs::msg::Path toPath(const std::vector<ImuState> & states);
diagnostic_msgs::msg::DiagnosticArray toDiagnostic(SlamStatus status,
                                                   const std::string & message,
                                                   double stamp_sec);

#endif  // IO_ROS_CONVERT_HPP
