#include "lidar_mapping_node.hpp"

#include <algorithm>
#include <csignal>

#include <pcl_conversions/pcl_conversions.h>

#include "common_define.h"

LidarMappingNode::LidarMappingNode(const rclcpp::NodeOptions &options) : Node("lidar_mapping_node", options)
{
  // 整数参数在 ROS 2 里是 int64，距离类参数是 double。declare_parameter 直接返回覆盖后的值。
  auto declareInt = [this](const char *name, int def) {
    return static_cast<int>(this->declare_parameter<int64_t>(name, static_cast<int64_t>(def)));
  };

  path_enable_ = declare_parameter<bool>("publish.path_enable", true);
  effect_map_enable_ = declare_parameter<bool>("publish.effect_map_enable", false);
  map_enable_ = declare_parameter<bool>("publish.map_enable", false);
  scan_publish_enable_ = declare_parameter<bool>("publish.scan_publish_enable", true);
  scan_bodyframe_publish_enable_ = declare_parameter<bool>("publish.scan_bodyframe_publish_enable", true);
  pcd_save_enable_ = declare_parameter<bool>("pcd_save.pcd_save_enable", false);
  map_file_path_ = declare_parameter<std::string>("map_file_path", "");

  const auto lid_topic = declare_parameter<std::string>("common.lid_topic", "/livox/lidar");
  const auto imu_topic = declare_parameter<std::string>("common.imu_topic", "/livox/imu");

  LidarInertialOdometry::Options mapping_options;
  mapping_options.dense_publish_enable = declare_parameter<bool>("publish.dense_publish_enable", true);
  mapping_options.num_max_iterations = declareInt("max_iteration", 4);
  mapping_options.time_sync_enable = declare_parameter<bool>("common.time_sync_enable", false);
  mapping_options.time_diff_lidar_to_imu = declare_parameter<double>("common.time_offset_lidar_to_imu", 0.0);
  mapping_options.filter_size_corner = declare_parameter<double>("filter_size_corner", 0.5);
  mapping_options.filter_size_surf = declare_parameter<double>("filter_size_surf", 0.5);
  mapping_options.filter_size_map = declare_parameter<double>("filter_size_map", 0.5);
  mapping_options.cube_len = declare_parameter<double>("cube_side_length", 200.0);
  mapping_options.det_range = static_cast<float>(declare_parameter<double>("mapping.det_range", 300.0));
  mapping_options.fov_deg = declare_parameter<double>("mapping.fov_degree", 180.0);
  mapping_options.gyr_cov = declare_parameter<double>("mapping.gyr_cov", 0.1);
  mapping_options.acc_cov = declare_parameter<double>("mapping.acc_cov", 0.1);
  mapping_options.b_gyr_cov = declare_parameter<double>("mapping.b_gyr_cov", 0.0001);
  mapping_options.b_acc_cov = declare_parameter<double>("mapping.b_acc_cov", 0.0001);
  mapping_options.blind = declare_parameter<double>("preprocess.blind", 0.5);
  mapping_options.scan_line = declareInt("preprocess.scan_line", 4);
  mapping_options.point_filter_num = declareInt("point_filter_num", 3);
  mapping_options.feature_extract_enable = declare_parameter<bool>("feature_extract_enable", false);
  mapping_options.runtime_pos_log = declare_parameter<bool>("runtime_pos_log_enable", false);
  mapping_options.extrinsic_estimation_enable = declare_parameter<bool>("mapping.extrinsic_estimation_enable", true);
  mapping_options.extrin_t =
      declare_parameter<std::vector<double>>("mapping.extrinsic_T", std::vector<double>{});
  mapping_options.extrin_r =
      declare_parameter<std::vector<double>>("mapping.extrinsic_R", std::vector<double>{});
  mapping_options.map_file_path = map_file_path_;
  mapping_options.pcd_save_enable = pcd_save_enable_.load();
  // interval 仍留在 yaml 里，当前存图路径不使用它。
  (void)declareInt("pcd_save.interval", -1);

  set_param_res_ = this->add_on_set_parameters_callback(
      std::bind(&LidarMappingNode::paramCallback, this, std::placeholders::_1));

  mapping_ = std::make_unique<LidarInertialOdometry>(mapping_options);

  path_.header.stamp = this->get_clock()->now();
  path_.header.frame_id = "camera_init";

  sub_pcl_pc_ = this->create_subscription<sensor_msgs::msg::PointCloud2>(
      lid_topic, rclcpp::SensorDataQoS(),
      [this](sensor_msgs::msg::PointCloud2::UniquePtr msg) { lidarCallback(std::move(msg)); });
  sub_imu_ = this->create_subscription<sensor_msgs::msg::Imu>(
      imu_topic, 10, [this](sensor_msgs::msg::Imu::UniquePtr msg) { imuCallback(std::move(msg)); });
  pub_laser_cloud_full_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered", 20);
  pub_laser_cloud_full_body_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered_body", 20);
  pub_laser_cloud_effect_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_effected", 20);
  pub_laser_cloud_map_ = this->create_publisher<sensor_msgs::msg::PointCloud2>("/lidar_map", 20);
  pub_odom_aft_mapped_ = this->create_publisher<nav_msgs::msg::Odometry>("/odometry", 20);
  pub_path_ = this->create_publisher<nav_msgs::msg::Path>("/path", 20);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  auto period_ms = std::chrono::milliseconds(static_cast<int64_t>(1000.0 / 100.0));
  timer_ = rclcpp::create_timer(this, this->get_clock(), period_ms, std::bind(&LidarMappingNode::timerCallback, this));
  auto map_period_ms = std::chrono::milliseconds(static_cast<int64_t>(1000.0));
  map_pub_timer_ = rclcpp::create_timer(this, this->get_clock(), map_period_ms, std::bind(&LidarMappingNode::mapPublishCallback, this));
  map_save_srv_ = this->create_service<std_srvs::srv::Trigger>(
      "map_save", std::bind(&LidarMappingNode::mapSaveCallback, this, std::placeholders::_1, std::placeholders::_2));

  RCLCPP_INFO(this->get_logger(), "Node init finished.");
}

LidarMappingNode::~LidarMappingNode()
{
  if (mapping_)
  {
    mapping_->saveScansOnExit();
    mapping_->writeTimeLog();
  }
}

void LidarMappingNode::lidarCallback(sensor_msgs::msg::PointCloud2::UniquePtr msg)
{
  mapping_->pushLidar(msg);
}

void LidarMappingNode::imuCallback(sensor_msgs::msg::Imu::UniquePtr msg)
{
  mapping_->pushImu(msg);
}

void LidarMappingNode::timerCallback()
{
  if (mapping_->processOnce() != LidarInertialOdometry::ScanStatus::Updated) return;
  publishOdometry();
  if (path_enable_) publishPath();
  if (scan_publish_enable_) publishCloud(pub_laser_cloud_full_, mapping_->worldCloud(), "camera_init");
  if (scan_publish_enable_ && scan_bodyframe_publish_enable_) publishCloud(pub_laser_cloud_full_body_, mapping_->bodyCloud(), "body");
  if (effect_map_enable_) publishCloud(pub_laser_cloud_effect_, mapping_->effectCloud(), "camera_init");
}

void LidarMappingNode::mapPublishCallback()
{
  if (map_enable_) publishCloud(pub_laser_cloud_map_, mapping_->accumulateMapCloud(), "camera_init");
}

void LidarMappingNode::mapSaveCallback(std_srvs::srv::Trigger::Request::ConstSharedPtr,
                                       std_srvs::srv::Trigger::Response::SharedPtr res)
{
  RCLCPP_INFO(this->get_logger(), "Saving map to %s...", map_file_path_.c_str());
  if (pcd_save_enable_)
  {
    mapping_->saveMap();
    res->success = true;
    res->message = "Map saved.";
  }
  else
  {
    res->success = false;
    res->message = "Map save disabled.";
  }
}

template<typename T>
void LidarMappingNode::setPosestamp(T &out) const
{
  const StateIkfom &state = mapping_->state();
  const Eigen::Quaterniond q = mapping_->orientation();
  out.pose.position.x = state.pos_(0);
  out.pose.position.y = state.pos_(1);
  out.pose.position.z = state.pos_(2);
  out.pose.orientation.x = q.x();
  out.pose.orientation.y = q.y();
  out.pose.orientation.z = q.z();
  out.pose.orientation.w = q.w();
}

void LidarMappingNode::publishOdometry()
{
  odom_aft_mapped_.header.frame_id = "camera_init";
  odom_aft_mapped_.child_frame_id = "body";
  odom_aft_mapped_.header.stamp = stamp_to_ros_time(mapping_->lidarEndTime());
  setPosestamp(odom_aft_mapped_.pose);
  pub_odom_aft_mapped_->publish(odom_aft_mapped_);
  auto covariance = mapping_->covariance();
  for (int i = 0; i < 6; i++)
  {
    int k = i < 3 ? i + 3 : i - 3;
    odom_aft_mapped_.pose.covariance[i * 6 + 0] = covariance(k, 3);
    odom_aft_mapped_.pose.covariance[i * 6 + 1] = covariance(k, 4);
    odom_aft_mapped_.pose.covariance[i * 6 + 2] = covariance(k, 5);
    odom_aft_mapped_.pose.covariance[i * 6 + 3] = covariance(k, 0);
    odom_aft_mapped_.pose.covariance[i * 6 + 4] = covariance(k, 1);
    odom_aft_mapped_.pose.covariance[i * 6 + 5] = covariance(k, 2);
  }

  geometry_msgs::msg::TransformStamped trans;
  trans.header.frame_id = "camera_init";
  trans.child_frame_id = "body";
  trans.header.stamp = odom_aft_mapped_.header.stamp;
  trans.transform.translation.x = odom_aft_mapped_.pose.pose.position.x;
  trans.transform.translation.y = odom_aft_mapped_.pose.pose.position.y;
  trans.transform.translation.z = odom_aft_mapped_.pose.pose.position.z;
  trans.transform.rotation.w = odom_aft_mapped_.pose.pose.orientation.w;
  trans.transform.rotation.x = odom_aft_mapped_.pose.pose.orientation.x;
  trans.transform.rotation.y = odom_aft_mapped_.pose.pose.orientation.y;
  trans.transform.rotation.z = odom_aft_mapped_.pose.pose.orientation.z;
  tf_broadcaster_->sendTransform(trans);
}

void LidarMappingNode::publishPath()
{
  setPosestamp(msg_body_pose_);
  msg_body_pose_.header.stamp = stamp_to_ros_time(mapping_->lidarEndTime());
  msg_body_pose_.header.frame_id = "camera_init";
  path_step_++;
  if (path_step_ % 10 == 0)
  {
    path_.poses.push_back(msg_body_pose_);
    pub_path_->publish(path_);
  }
}

rcl_interfaces::msg::SetParametersResult LidarMappingNode::paramCallback(
    const std::vector<rclcpp::Parameter> &parameters)
{
  // 这几项每次发布或存图时再读。其余参数已交给 LidarInertialOdometry，运行中修改不会进算法。
  bool value = false;
  if (getParam(parameters, "publish.path_enable", value)) path_enable_ = value;
  if (getParam(parameters, "publish.effect_map_enable", value)) effect_map_enable_ = value;
  if (getParam(parameters, "publish.map_enable", value)) map_enable_ = value;
  if (getParam(parameters, "publish.scan_publish_enable", value)) scan_publish_enable_ = value;
  if (getParam(parameters, "publish.scan_bodyframe_publish_enable", value)) scan_bodyframe_publish_enable_ = value;
  if (getParam(parameters, "pcd_save.pcd_save_enable", value)) pcd_save_enable_ = value;

  rcl_interfaces::msg::SetParametersResult result;
  result.successful = true;
  result.reason = "success";
  return result;
}

void LidarMappingNode::publishCloud(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr &publisher,
                                    const PointCloudXYZI::Ptr &cloud, const std::string &frame_id)
{
  sensor_msgs::msg::PointCloud2 msg;
  pcl::toROSMsg(*cloud, msg);
  msg.header.stamp = stamp_to_ros_time(mapping_->lidarEndTime());
  msg.header.frame_id = frame_id;
  publisher->publish(msg);
}

int main(int argc, char **argv)
{
  rclcpp::init(argc, argv);
  auto node = std::make_shared<LidarMappingNode>();
  rclcpp::spin(node);
  if (rclcpp::ok()) rclcpp::shutdown();
  return 0;
}
