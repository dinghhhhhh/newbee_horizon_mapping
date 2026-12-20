#ifndef FAST_LIO_LIDAR_MAPPING_NODE_HPP
#define FAST_LIO_LIDAR_MAPPING_NODE_HPP

// ROS 节点。只负责参数、订阅、发布、TF 和存图服务，估计在 LidarInertialOdometry 里。

#include <algorithm>
#include <atomic>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "lidar_inertial_odometry.hpp"

class LidarMappingNode : public rclcpp::Node
{
public:
  explicit LidarMappingNode(const rclcpp::NodeOptions &options = rclcpp::NodeOptions());
  ~LidarMappingNode() override;

private:
  void lidarCallback(sensor_msgs::msg::PointCloud2::UniquePtr msg);
  void imuCallback(sensor_msgs::msg::Imu::UniquePtr msg);
  void timerCallback();
  void mapPublishCallback();
  void mapSaveCallback(std_srvs::srv::Trigger::Request::ConstSharedPtr req,
                       std_srvs::srv::Trigger::Response::SharedPtr res);
  template<typename T>
  void setPosestamp(T &out) const;
  void publishOdometry();
  void publishPath();
  void publishCloud(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &publisher,
                    const PointCloudXYZI::Ptr &cloud, const std::string &frame_id);
  rcl_interfaces::msg::SetParametersResult paramCallback(const std::vector<rclcpp::Parameter> &parameters);
  template<typename T>
  bool getParam(const std::vector<rclcpp::Parameter> &parameters, const std::string &name, T &value)
  {
    auto it = std::find_if(parameters.cbegin(), parameters.cend(), [&name](const rclcpp::Parameter &parameter) {
      return parameter.get_name() == name;
    });
    if (it == parameters.cend()) return false;
    value = it->template get_value<T>();
    return true;
  }

  std::unique_ptr<LidarInertialOdometry> mapping_;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_full_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_full_body_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_effect_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_map_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_aft_mapped_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl_pc_;

  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::TimerBase::SharedPtr timer_;
  rclcpp::TimerBase::SharedPtr map_pub_timer_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr map_save_srv_;
  OnSetParametersCallbackHandle::SharedPtr set_param_res_;

  nav_msgs::msg::Path path_;
  nav_msgs::msg::Odometry odom_aft_mapped_;
  geometry_msgs::msg::PoseStamped msg_body_pose_;

  std::atomic<bool> path_enable_{true};
  std::atomic<bool> effect_map_enable_{false};
  std::atomic<bool> map_enable_{false};
  std::atomic<bool> scan_publish_enable_{true};
  std::atomic<bool> scan_bodyframe_publish_enable_{true};
  std::atomic<bool> pcd_save_enable_{false};
  std::string map_file_path_;
  int path_step_ = 0;
};

#endif
