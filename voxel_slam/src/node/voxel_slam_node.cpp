/**
 * @file voxel_slam_node.cpp
 * @brief VoxelSlamNode：ROS 2 参数、传感器回调、点云发布与 TF
 */

#include <chrono>

#include <geometry_msgs/msg/transform_stamped.hpp>
#include <pcl_conversions/pcl_conversions.h>

#include "io/lidar_parser.hpp"
#include "mapping/octree.hpp"
#include "node/ros2.hpp"
#include "io/ros_convert.hpp"
#include "common/slam_runtime.hpp"
#include "node/voxel_slam_node.hpp"

namespace
{
double stampToSec(const builtin_interfaces::msg::Time & stamp)
{
  return rclcpp::Time(stamp).seconds();
}
}  // namespace

VoxelSlamNode::VoxelSlamNode(const rclcpp::NodeOptions & options)
: Node("voxelslam", options)
{
  setSlamSink(this);
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);

  pub_cmap_ = create_publisher<sensor_msgs::msg::PointCloud2>("/map_cmap", 100);
  pub_pmap_ = create_publisher<sensor_msgs::msg::PointCloud2>("/map_pmap", 100);
  pub_scan_ = create_publisher<sensor_msgs::msg::PointCloud2>("/map_scan", 100);
  pub_init_ = create_publisher<sensor_msgs::msg::PointCloud2>("/map_init", 100);
  pub_test_ = create_publisher<sensor_msgs::msg::PointCloud2>("/map_test", 100);
  pub_curr_path_ = create_publisher<sensor_msgs::msg::PointCloud2>("/map_path", 100);
  pub_prev_path_ = create_publisher<sensor_msgs::msg::PointCloud2>("/map_true", 100);
  pub_odom_ = create_publisher<nav_msgs::msg::Odometry>("/voxel_slam/odometry", 20);
  pub_nav_path_ = create_publisher<nav_msgs::msg::Path>("/voxel_slam/path", 20);
  pub_diag_ = create_publisher<diagnostic_msgs::msg::DiagnosticArray>("/diagnostics", 10);
  nav_path_.header.frame_id = "camera_init";

  config_ = loadConfig();
  point_filter_num_ = config_.point_filter_num;
  // 盲区比较使用距离平方，避免每点开方。
  blind_sq_ = config_.blind * config_.blind;
  slam_ = std::make_unique<VoxelSlamEngine>(config_);

  sub_imu_ = create_subscription<sensor_msgs::msg::Imu>(
    config_.imu_topic, rclcpp::SensorDataQoS().keep_last(400),
    [this](const sensor_msgs::msg::Imu::ConstSharedPtr msg)
    {
      onImu(msg);
    });
  // Mid360(s) 只订阅带 timestamp 的 PointCloud2。
  sub_pcl_ = create_subscription<sensor_msgs::msg::PointCloud2>(
    config_.lid_topic, rclcpp::SensorDataQoS().keep_last(20),
    [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg)
    {
      onCloud(msg);
    });
  finish_timer_ = create_wall_timer(std::chrono::milliseconds(100),
                                    [this]()
                                    {
                                      onFinishTimer();
                                    });
  slam_->start();
}

VoxelSlamNode::~VoxelSlamNode()
{
  finish_timer_.reset();
  if (slam_)
  {
    slam_->stop();
  }
  if (slamSink() == this)
  {
    setSlamSink(nullptr);
  }
}

bool VoxelSlamNode::ok() const
{
  return rclcpp::ok();
}

double VoxelSlamNode::nowSec() const
{
  return now().seconds();
}

void VoxelSlamNode::publishCloud(CloudId id, const pcl::PointCloud<PointType> & pl)
{
  sensor_msgs::msg::PointCloud2 output;
  pcl::toROSMsg(pl, output);
  output.header.frame_id = "camera_init";
  output.header.stamp = now();
  publishCloudMsg(id, output);
}

void VoxelSlamNode::publishCloud(CloudId id, const pcl::PointCloud<pcl::PointXYZI> & pl)
{
  sensor_msgs::msg::PointCloud2 output;
  pcl::toROSMsg(pl, output);
  output.header.frame_id = "camera_init";
  output.header.stamp = now();
  publishCloudMsg(id, output);
}

void VoxelSlamNode::publishCloudMsg(CloudId id, const sensor_msgs::msg::PointCloud2 & msg)
{
  switch (id)
  {
    case CloudId::Scan:
      pub_scan_->publish(msg);
      break;
    case CloudId::Cmap:
      pub_cmap_->publish(msg);
      break;
    case CloudId::Pmap:
      pub_pmap_->publish(msg);
      break;
    case CloudId::Init:
      pub_init_->publish(msg);
      break;
    case CloudId::Test:
      pub_test_->publish(msg);
      break;
    case CloudId::CurrPath:
      pub_curr_path_->publish(msg);
      break;
    case CloudId::PrevPath:
      pub_prev_path_->publish(msg);
      break;
  }
}

void VoxelSlamNode::publishTf(const Eigen::Matrix3d & rot, const Eigen::Vector3d & pos)
{
  publishTf(rot, pos, now().seconds());
}

void VoxelSlamNode::publishTf(const Eigen::Matrix3d & rot, const Eigen::Vector3d & pos, double stamp_sec)
{
  Eigen::Quaterniond q_this(rot);
  geometry_msgs::msg::TransformStamped transform;
  transform.header.stamp = rclcpp::Time(static_cast<int64_t>(stamp_sec * 1e9));
  transform.header.frame_id = "camera_init";
  transform.child_frame_id = "aft_mapped";
  transform.transform.translation.x = pos.x();
  transform.transform.translation.y = pos.y();
  transform.transform.translation.z = pos.z();
  transform.transform.rotation.w = q_this.w();
  transform.transform.rotation.x = q_this.x();
  transform.transform.rotation.y = q_this.y();
  transform.transform.rotation.z = q_this.z();
  tf_broadcaster_->sendTransform(transform);
}

void VoxelSlamNode::publishOdometry(const ImuState & state)
{
  pub_odom_->publish(toOdometry(state));
}

void VoxelSlamNode::appendPath(const ImuState & state)
{
  appendPathPose(nav_path_, state);
  pub_nav_path_->publish(nav_path_);
}

void VoxelSlamNode::resetPath(const std::vector<ImuState> & states)
{
  nav_path_ = toPath(states);
  pub_nav_path_->publish(nav_path_);
}

void VoxelSlamNode::publishStatus(SlamStatus status, const std::string & message, double stamp_sec)
{
  pub_diag_->publish(toDiagnostic(status, message, stamp_sec));
}

void VoxelSlamNode::logWarn(const std::string & msg)
{
  RCLCPP_WARN(get_logger(), "%s", msg.c_str());
}

VoxelSlamConfig VoxelSlamNode::loadConfig()
{
  VoxelSlamConfig config;
  config.lid_topic = getParam<std::string>(*this, "General.lid_topic", "/livox/lidar");
  config.imu_topic = getParam<std::string>(*this, "General.imu_topic", "/livox/imu");
  config.bagname = getParam<std::string>(*this, "General.bagname", "site3_handheld_4");
  config.savepath = getParam<std::string>(*this, "General.save_path", "");
  config.previous_map = getParam<std::string>(*this, "General.previous_map", "");
  config.blind = getParam<double>(*this, "General.blind", 0.1);
  config.point_filter_num = getParam<int>(*this, "General.point_filter_num", 3);
  config.extrinsic_tran =
    getParam<std::vector<double>>(*this, "General.extrinsic_tran", std::vector<double>{0, 0, 0});
  config.extrinsic_rota = getParam<std::vector<double>>(
    *this, "General.extrinsic_rota", std::vector<double>{1, 0, 0, 0, 1, 0, 0, 0, 1});
  config.is_save_map = getParam<int>(*this, "General.is_save_map", 0);
  config.finish = getParam<bool>(*this, "finish", false);

  config.odom_cov_gyr = getParam<double>(*this, "Odometry.cov_gyr", 0.1);
  config.odom_cov_acc = getParam<double>(*this, "Odometry.cov_acc", 0.1);
  config.odom_rdw_gyr = getParam<double>(*this, "Odometry.rdw_gyr", 1e-4);
  config.odom_rdw_acc = getParam<double>(*this, "Odometry.rdw_acc", 1e-4);
  config.down_size = getParam<double>(*this, "Odometry.down_size", 0.1);
  config.dept_err = getParam<double>(*this, "Odometry.dept_err", 0.02);
  config.beam_err = getParam<double>(*this, "Odometry.beam_err", 0.05);
  config.voxel_size = getParam<double>(*this, "Odometry.voxel_size", 1);
  config.min_eigen_value = getParam<double>(*this, "Odometry.min_eigen_value", 0.0025);
  config.degrade_bound = getParam<int>(*this, "Odometry.degrade_bound", 10);
  config.point_notime = getParam<int>(*this, "Odometry.point_notime", 0);

  config.win_size = getParam<int>(*this, "LocalBA.win_size", 10);
  config.max_layer = getParam<int>(*this, "LocalBA.max_layer", 2);
  config.lba_cov_gyr = getParam<double>(*this, "LocalBA.cov_gyr", 0.1);
  config.lba_cov_acc = getParam<double>(*this, "LocalBA.cov_acc", 0.1);
  config.lba_rdw_gyr = getParam<double>(*this, "LocalBA.rdw_gyr", 1e-4);
  config.lba_rdw_acc = getParam<double>(*this, "LocalBA.rdw_acc", 1e-4);
  config.min_ba_point = getParam<int>(*this, "LocalBA.min_ba_point", 20);
  config.plane_eigen_value_thre = getParam<std::vector<double>>(
    *this, "LocalBA.plane_eigen_value_thre", std::vector<double>({1, 1, 1, 1}));
  config.imu_coef = getParam<double>(*this, "LocalBA.imu_coef", 1e-4);
  config.thread_num = getParam<int>(*this, "LocalBA.thread_num", 5);

  config.jud_default = getParam<double>(*this, "Loop.jud_default", 0.45);
  config.icp_eigval = getParam<double>(*this, "Loop.icp_eigval", 14);
  config.ratio_drift = getParam<double>(*this, "Loop.ratio_drift", 0.05);
  config.curr_halt = getParam<int>(*this, "Loop.curr_halt", 10);
  config.prev_halt = getParam<int>(*this, "Loop.prev_halt", 30);
  config.loop_acsize = getParam<int>(*this, "Loop.acsize", 10);
  config.loop_mgsize = getParam<int>(*this, "Loop.mgsize", 5);

  config.gba_voxel_size = getParam<double>(*this, "GBA.voxel_size", 1.0);
  config.gba_min_eigen_value = getParam<double>(*this, "GBA.min_eigen_value", 0.01);
  config.gba_eigen_value_array = getParam<std::vector<double>>(*this, "GBA.eigen_value_array",
                                                               std::vector<double>({1, 1, 1, 1}));
  config.gba_total_max_iter = getParam<int>(*this, "GBA.total_max_iter", 1);
  return config;
}

double VoxelSlamNode::parseLidar(const sensor_msgs::msg::PointCloud2 & msg,
                                 pcl::PointCloud<PointType> & pl_full) const
{
  LidarParseConfig config;
  config.blind = config_.blind;
  config.point_filter_num = point_filter_num_;
  double stamp_sec = 0.0;
  if (!parseMid360Cloud(msg, config, pl_full, stamp_sec))
  {
    RCLCPP_WARN(get_logger(), "Drop Mid360(s) PointCloud2: missing fields or invalid layout");
    return stamp_sec;
  }
  return stamp_sec;
}

void VoxelSlamNode::onImu(const sensor_msgs::msg::Imu::ConstSharedPtr & msg)
{
  static int flag = 1;
  if (flag)
  {
    flag = 0;
    printf("Time0: %lf\n", stampToSec(msg->header.stamp));
  }

  auto sample = std::make_shared<ImuSample>();
  sample->t = stampToSec(msg->header.stamp);
  sample->acc << msg->linear_acceleration.x, msg->linear_acceleration.y, msg->linear_acceleration.z;
  sample->gyr << msg->angular_velocity.x, msg->angular_velocity.y, msg->angular_velocity.z;
  slam_->pushImu(sample);
}

void VoxelSlamNode::onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr & msg)
{
  pcl::PointCloud<PointType>::Ptr pl_ptr(new pcl::PointCloud<PointType>());
  const double t0 = parseLidar(*msg, *pl_ptr);
  if (!prepareLidarFrame(*pl_ptr))
  {
    RCLCPP_WARN(get_logger(), "Drop empty or out-of-window Mid360(s) scan");
    return;
  }

  slam_->pushLidar(pl_ptr, t0);
}

void VoxelSlamNode::onFinishTimer()
{
  if (slam_)
  {
    slam_->requestFinish(getParam<bool>(*this, "finish", false));
  }
}

#include "rclcpp_components/register_node_macro.hpp"

using namespace std;
RCLCPP_COMPONENTS_REGISTER_NODE(VoxelSlamNode)
