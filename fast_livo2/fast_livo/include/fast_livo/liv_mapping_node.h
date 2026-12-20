/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#ifndef LIV_MAPPING_NODE_H
#define LIV_MAPPING_NODE_H

#include <livo_imu/imu_propagator.h>
#include <fast_livo/camera_loader.h>
#include <livo_preprocess/mid360s_preprocessor.h>
#include <livo_vio/vio_manager.h>
#include <cv_bridge/cv_bridge.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <image_transport/image_transport.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <nav_msgs/msg/path.hpp>
#include <tf2_ros/transform_broadcaster.h>
#include <visualization_msgs/msg/marker.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

// 主节点。订阅雷达 PointCloud2、IMU、图像，按时间切成 LIO / VIO 测量，
// 调用 IMU 传播、体素地图匹配和直接法视觉更新，并发布里程计与彩色点云。
class LivMappingNode
{
public:
  explicit LivMappingNode(const rclcpp::Node::SharedPtr &node);
  ~LivMappingNode();
  void initializeSubscribersAndPublishers();
  void initializeComponents();
  void initializeFiles();
  void run();
  void gravityAlignment();           // 初始化完成后把重力转到世界系 -Z
  void handleFirstFrame();
  void stateEstimationAndMapping();  // 按 lio_vio_flg 分到 handleLio / handleVio
  void handleVio();
  void handleLio();
  void savePcd();
  void processImu();                 // IMU 预测 + 去畸变，结果写入 state_ 与 feats_undistort_

  bool syncPackages(ScanMeasurement &meas); // 按 slam_mode_ 组一包测量，数据不够返回 false
  void propImuOnce(FilterState &imu_prop_state, const double dt, V3D acc_avr, V3D angvel_avr);
  void imuPropCallback();            // 4 ms 定时器，用最新 IMU 把位姿推到当前时刻
  void transformLidar(const Eigen::Matrix3d rot, const Eigen::Vector3d t, const PointCloudXYZI::Ptr &input_cloud, PointCloudXYZI::Ptr &trans_cloud);
  void pointBodyToWorld(const PointType &pi, PointType &po);
  void rgbPointBodyLidarToImu(PointType const *const pi, PointType *const po);
  void rgbPointBodyToWorld(PointType const *const pi, PointType *const po);
  void lidarPclCbk(const sensor_msgs::msg::PointCloud2::ConstSharedPtr &msg_in);
  void imuCbk(const sensor_msgs::msg::Imu::ConstSharedPtr &msg_in);
  void imgCbk(const sensor_msgs::msg::Image::ConstSharedPtr &msg_in);
  void publishImgRgb(const image_transport::Publisher & pub_image_, VioManagerPtr vio_manager_);
  void publishFrameWorld(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pub_laser_cloud_full_res_, VioManagerPtr vio_manager_);
  void publishVisualSubMap(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pub_sub_visual_map_);
  void publishEffectWorld(const rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr & pub_laser_cloud_effect_, const std::vector<PointToPlane> &ptpl_list);
  void publishOdometry(const rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr & pub_odom_aft_mapped_);
  void publishMavros(const rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr & mavros_pose_publisher_);
  void publishPath(const rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr & pub_path_);
  void readParameters();
  template <typename T> void setPoseStamp(T &out);
  template <typename T> void pointBodyToWorld(const Eigen::Matrix<T, 3, 1> &pi, Eigen::Matrix<T, 3, 1> &po);
  template <typename T> Eigen::Matrix<T, 3, 1> pointBodyToWorld(const Eigen::Matrix<T, 3, 1> &pi);
  cv::Mat getImageFromMsg(const sensor_msgs::msg::Image::ConstSharedPtr &img_msg);

  std::mutex mtx_buffer_, mtx_buffer_imu_prop_;
  std::condition_variable sig_buffer_;

  SlamMode slam_mode_;
  std::unordered_map<VoxelIndex, VoxelOctoTree *> voxel_map_;

  string root_dir_;
  string lid_topic_, imu_topic_, seq_name_, img_topic_;
  V3D ext_t_;
  M3D ext_r_;

  int feats_down_size_ = 0, max_iterations_ = 0;

  double res_mean_last_ = 0.05;
  double gyr_cov_ = 0, acc_cov_ = 0, inv_expo_cov_ = 0;
  double blind_rgb_points_ = 0.0;
  double last_timestamp_lidar_ = -1.0, last_timestamp_imu_ = -1.0, last_timestamp_img_ = -1.0;
  double filter_size_surf_min_ = 0;
  double filter_size_pcd_ = 0;
  double first_lidar_time_ = 0.0;
  double match_time_ = 0, solve_time_ = 0, solve_const_h_time_ = 0;

  bool lidar_map_inited_ = false, pcd_save_en_ = false, img_save_en_ = false, pub_effect_point_en_ = false, pose_output_en_ = false, ros_driver_fix_en_ = false;
  int img_save_interval_ = 1, pcd_save_interval_ = -1, pcd_save_type_ = 0;
  int pub_scan_num_ = 1;

  FilterState imu_propagate_, latest_ekf_state_;

  bool new_imu_ = false, state_update_flg_ = false, imu_prop_enable_ = true, ekf_finish_once_ = false;
  deque<sensor_msgs::msg::Imu> prop_imu_buffer_;
  sensor_msgs::msg::Imu newest_imu_;
  double latest_ekf_time_;
  nav_msgs::msg::Odometry imu_prop_odom_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_imu_prop_odom_;
  double imu_time_offset_ = 0.0;
  double lidar_time_offset_ = 0.0;

  bool gravity_align_en_ = false, gravity_align_finished_ = false;

  bool sync_jump_flag_ = false;

  bool lidar_pushed_ = false, imu_en_, gravity_est_en_, flg_reset_ = false, ba_bg_est_en_ = true;
  bool dense_map_en_ = false;
  int img_en_ = 1, imu_int_frame_ = 3;
  bool normal_en_ = true;
  bool exposure_estimate_en_ = false;
  double exposure_time_init_ = 0.0;
  bool inverse_composition_en_ = false;
  bool raycast_en_ = false;
  int lidar_en_ = 1;
  bool is_first_frame_ = false;
  int grid_size_, patch_size_, grid_n_width_, grid_n_height_, patch_pyrimid_level_;
  double outlier_threshold_;
  double plot_time_;
  int frame_cnt_;
  double img_time_offset_ = 0.0;
  deque<PointCloudXYZI::Ptr> lid_raw_data_buffer_;
  deque<double> lid_header_time_buffer_;
  deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_buffer_;
  deque<cv::Mat> img_buffer_;
  deque<double> img_time_buffer_;
  vector<CovariancePoint> pv_list_;
  vector<double> extrin_t_;
  vector<double> extrin_r_;
  vector<double> camera_extrin_t_;
  vector<double> camera_extrin_r_;
  double img_point_cov_;

  PointCloudXYZI::Ptr visual_sub_map_;
  PointCloudXYZI::Ptr feats_undistort_;
  PointCloudXYZI::Ptr feats_down_body_;
  PointCloudXYZI::Ptr feats_down_world_;
  PointCloudXYZI::Ptr pcl_w_wait_pub_;
  PointCloudXYZI::Ptr pcl_wait_pub_;
  PointCloudXYZRGB::Ptr pcl_wait_save_;
  PointCloudXYZI::Ptr pcl_wait_save_intensity_;

  ofstream fout_pre_, fout_out_, fout_visual_pos_, fout_lidar_pos_, fout_points_;

  pcl::VoxelGrid<PointType> down_size_filter_surf_;

  V3D euler_cur_;

  ScanMeasurement lidar_measures_;
  FilterState state_;
  FilterState state_propagat_;

  nav_msgs::msg::Path path_;
  nav_msgs::msg::Odometry odom_aft_mapped_;
  geometry_msgs::msg::Quaternion geo_quat_;
  geometry_msgs::msg::PoseStamped msg_body_pose_;

  Mid360sPreprocessorPtr pre_;
  ImuPropagatorPtr imu_;
  VoxelMapManagerPtr voxelmap_manager_;
  VioManagerPtr vio_manager_;

  rclcpp::Node::SharedPtr node_;
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
  rclcpp::Publisher<visualization_msgs::msg::Marker>::SharedPtr plane_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr voxel_pub_;
  rclcpp::Subscription<sensor_msgs::msg::PointCloud2>::SharedPtr sub_pcl_;
  rclcpp::Subscription<sensor_msgs::msg::Imu>::SharedPtr sub_imu_;
  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr sub_img_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_full_res_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr pub_normal_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_sub_visual_map_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_effect_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_map_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr pub_odom_aft_mapped_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr pub_path_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_dyn_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_dyn_rmed_;
  rclcpp::Publisher<sensor_msgs::msg::PointCloud2>::SharedPtr pub_laser_cloud_dyn_dbg_;
  image_transport::Publisher pub_image_;
  rclcpp::Publisher<geometry_msgs::msg::PoseStamped>::SharedPtr mavros_pose_publisher_;
  rclcpp::TimerBase::SharedPtr imu_prop_timer_;

  int frame_num_ = 0;
  double aver_time_consu_ = 0;
  double aver_time_icp_ = 0;
  double aver_time_map_inre_ = 0;
  bool colmap_output_en_ = false;
};
#endif
