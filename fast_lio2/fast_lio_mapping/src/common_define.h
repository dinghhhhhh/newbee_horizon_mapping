#ifndef COMMON_DEFINE_H
#define COMMON_DEFINE_H

#include <deque>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>

#include <utils/geometry.h>
#include <utils/macros.h>
#include <utils/ros_time.h>
#include <utils/so3_math.h>
#include <utils/types.h>

using namespace std;
using namespace Eigen;

#define LIDAR_SP_LEN (2)
#define DEBUG_FILE_DIR(name) (string(string(ROOT_DIR) + "runtime_log/" + name))

// 一帧要一起处理的数据。lidar 已按点的时间排好，curvature 是相对帧起点的毫秒。
// imu 覆盖从上一帧末尾到本帧雷达结束时刻。
struct MeasureGroup
{
  MeasureGroup()
  {
    lidar_beg_time_ = 0.0;
    this->lidar_.reset(new PointCloudXYZI());
  };
  double lidar_beg_time_;
  double lidar_end_time_;
  PointCloudXYZI::Ptr lidar_;
  deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_;
};

#endif  // COMMON_DEFINE_H
