/**
 * @file voxel_slam_node.hpp
 * @brief Voxel-SLAM 的 ROS 2 组件：参数、订阅、发布、TF 与 SlamSink
 */

#ifndef NODE_VOXEL_SLAM_NODE_HPP
#define NODE_VOXEL_SLAM_NODE_HPP

#include <memory>

#include <diagnostic_msgs/msg/diagnostic_array.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tf2_ros/transform_broadcaster.h>

#include "io/slam_sink.hpp"
#include "engine/voxel_slam_engine.hpp"

class VoxelSlamNode : public rclcpp::Node, public SlamSink
{
public:
  explicit VoxelSlamNode(const rclcpp::NodeOptions & options);
  ~VoxelSlamNode() override;

  double nowSec() const override;

  bool ok() const override;
  void logWarn(const std::string & msg) override;
  void publishTf(const Eigen::Matrix3d & rot, const Eigen::Vector3d & pos) override;
  void publishTf(const Eigen::Matrix3d & rot, const Eigen::Vector3d & pos, double stamp_sec) override;
  void publishCloud(CloudId id, const pcl::PointCloud<PointType> & pl) override;
  void publishCloud(CloudId id, const pcl::PointCloud<pcl::PointXYZI> & pl) override;
  void publishOdometry(const ImuState & state) override;
  void appendPath(const ImuState & state) override;
  void resetPath(const std::vector<ImuState> & states) override;
  void publishStatus(SlamStatus status, const std::string & message, double stamp_sec) override;

  void publishCloudMsg(CloudId id, const sensor_msgs::msg::PointCloud2 & msg);

private:
  VoxelSlamConfig loadConfig();

  double parseLidar(const sensor_msgs::msg::PointCloud2 & msg,
                    pcl::PointCloud<PointType> & pl_full) const;

  void onImu(const sensor_msgs::msg::Imu::ConstSharedPtr & msg);
  void onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg);
  void onFinishTimer();

  VoxelSlamConfig config_;
  std::unique_ptr<VoxelSlamEngine> slam_;
  int point_filter_num_ = 3;
  double blind_sq_ = 1.0;

  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_scan_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_cmap_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_pmap_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_init_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_test_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_curr_path_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_prev_path_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_nav_path_;
  rclcpp::Publisher<diagnostic_msgs::msg::DiagnosticArray>::SharedPtr pub_diag_;
  
  nav_msgs::msg::Path nav_path_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl_;
  rclcpp::TimerBase::SharedPtr finish_timer_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
};

#endif  // NODE_VOXEL_SLAM_NODE_HPP
