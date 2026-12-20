#pragma once

#include <utils/ros_time.h>

// 把旧 ROS 1 日志宏接到 rclcpp。各算法包共用 logger 名 fast_livo。
#define ROS_INFO(...) RCLCPP_INFO(rclcpp::get_logger("fast_livo"), __VA_ARGS__)
#define ROS_WARN(...) RCLCPP_WARN(rclcpp::get_logger("fast_livo"), __VA_ARGS__)
#define ROS_ERROR(...) RCLCPP_ERROR(rclcpp::get_logger("fast_livo"), __VA_ARGS__)
#define ROS_ASSERT(cond) assert(cond)
