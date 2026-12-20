/* 
This file is part of FAST-LIVO2: Fast, Direct LiDAR-Inertial-Visual Odometry.

Developer: Chunran Zheng <zhengcr@connect.hku.hk>

For commercial use, please contact me at <zhengcr@connect.hku.hk> or
Prof. Fu Zhang at <fuzhang@hku.hk>.

This file is subject to the terms and conditions outlined in the 'LICENSE' file,
which is included as part of this source code package.
*/

#include <fast_livo/liv_mapping_node.h>

#include <chrono>
#include <filesystem>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>

// LivMappingNode 负责 ROS 接口和主循环。估计本身在 ImuPropagator、VoxelMapManager、VioManager 里。

namespace
{
template <typename T>
T declare_and_get(rclcpp::Node &node_, const std::string &name, const T &default_value)
{
  if (!node_.has_parameter(name)) { node_.declare_parameter<T>(name, default_value); }
  return node_.get_parameter(name).get_value<T>();
}

int declare_and_get_int(rclcpp::Node &node_, const std::string &name, int default_value)
{
  if (!node_.has_parameter(name)) { node_.declare_parameter<int64_t>(name, static_cast<int64_t>(default_value)); }
  const auto param = node_.get_parameter(name);
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) { return static_cast<int>(param.as_int()); }
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) { return static_cast<int>(param.as_double()); }
  return default_value;
}

double declare_and_get_double(rclcpp::Node &node_, const std::string &name, double default_value)
{
  if (!node_.has_parameter(name))
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    node_.declare_parameter(name, rclcpp::ParameterValue(default_value), descriptor);
  }
  const auto param = node_.get_parameter(name);
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE) { return param.as_double(); }
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER) { return static_cast<double>(param.as_int()); }
  return default_value;
}

std::vector<double> declare_and_get_double_vector(rclcpp::Node &node_, const std::string &name, const std::vector<double> &default_value)
{
  if (!node_.has_parameter(name))
  {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.dynamic_typing = true;
    node_.declare_parameter(name, rclcpp::ParameterValue(default_value), descriptor);
  }
  const auto param = node_.get_parameter(name);
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_DOUBLE_ARRAY) { return param.as_double_array(); }
  if (param.get_type() == rclcpp::ParameterType::PARAMETER_INTEGER_ARRAY)
  {
    const auto values = param.as_integer_array();
    return std::vector<double>(values.begin(), values.end());
  }
  return default_value;
}
}  // namespace

LivMappingNode::LivMappingNode(const rclcpp::Node::SharedPtr &node_in)
    : ext_t_(0, 0, 0),
      ext_r_(M3D::Identity()),
      node_(node_in)
{
  extrin_t_.assign(3, 0.0);
  extrin_r_.assign(9, 0.0);
  camera_extrin_t_.assign(3, 0.0);
  camera_extrin_r_.assign(9, 0.0);

  pre_.reset(new Mid360sPreprocessor());
  imu_.reset(new ImuPropagator());

  readParameters();
  VoxelMapConfig voxel_config;
  load_voxel_config(*node_, voxel_config);

  visual_sub_map_.reset(new PointCloudXYZI());
  feats_undistort_.reset(new PointCloudXYZI());
  feats_down_body_.reset(new PointCloudXYZI());
  feats_down_world_.reset(new PointCloudXYZI());
  pcl_w_wait_pub_.reset(new PointCloudXYZI());
  pcl_wait_pub_.reset(new PointCloudXYZI());
  pcl_wait_save_.reset(new PointCloudXYZRGB());
  pcl_wait_save_intensity_.reset(new PointCloudXYZI());
  voxelmap_manager_.reset(new VoxelMapManager(voxel_config, voxel_map_));
  vio_manager_.reset(new VioManager());
  root_dir_ = ROOT_DIR;
  initializeFiles();
  initializeComponents();
  path_.header.stamp = now_stamp(*node_);
  path_.header.frame_id = "camera_init";
  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*node_);
}

LivMappingNode::~LivMappingNode() {}

void LivMappingNode::readParameters()
{
  // 外参在 initializeComponents 里装进 ext_t_ / ext_r_ 以及相机 Rcl / Pcl。
  lid_topic_ = declare_and_get<string>(*node_, "common.lid_topic", "/livox/lidar");
  imu_topic_ = declare_and_get<string>(*node_, "common.imu_topic", "/livox/imu");
  ros_driver_fix_en_ = declare_and_get<bool>(*node_, "common.ros_driver_bug_fix", false);
  img_en_ = declare_and_get_int(*node_, "common.img_en", 1);
  lidar_en_ = declare_and_get_int(*node_, "common.lidar_en", 1);
  img_topic_ = declare_and_get<string>(*node_, "common.img_topic", "/left_camera/image");

  normal_en_ = declare_and_get<bool>(*node_, "vio.normal_en", true);
  inverse_composition_en_ = declare_and_get<bool>(*node_, "vio.inverse_composition_en", false);
  max_iterations_ = declare_and_get_int(*node_, "vio.max_iterations", 5);
  img_point_cov_ = declare_and_get_double(*node_, "vio.img_point_cov", 100);
  raycast_en_ = declare_and_get<bool>(*node_, "vio.raycast_en", false);
  exposure_estimate_en_ = declare_and_get<bool>(*node_, "vio.exposure_estimate_en", true);
  inv_expo_cov_ = declare_and_get_double(*node_, "vio.inv_expo_cov", 0.2);
  grid_size_ = declare_and_get_int(*node_, "vio.grid_size", 5);
  grid_n_height_ = declare_and_get_int(*node_, "vio.grid_n_height", 17);
  patch_pyrimid_level_ = declare_and_get_int(*node_, "vio.patch_pyrimid_level", 3);
  patch_size_ = declare_and_get_int(*node_, "vio.patch_size", 8);
  outlier_threshold_ = declare_and_get_double(*node_, "vio.outlier_threshold", 1000);

  exposure_time_init_ = declare_and_get_double(*node_, "time_offset.exposure_time_init", 0.0);
  img_time_offset_ = declare_and_get_double(*node_, "time_offset.img_time_offset", 0.0);
  imu_time_offset_ = declare_and_get_double(*node_, "time_offset.imu_time_offset", 0.0);
  lidar_time_offset_ = declare_and_get_double(*node_, "time_offset.lidar_time_offset", 0.0);
  imu_prop_enable_ = declare_and_get<bool>(*node_, "uav.imu_rate_odom", false);
  gravity_align_en_ = declare_and_get<bool>(*node_, "uav.gravity_align_en", false);

  seq_name_ = declare_and_get<string>(*node_, "evo.seq_name", "01");
  pose_output_en_ = declare_and_get<bool>(*node_, "evo.pose_output_en", false);
  gyr_cov_ = declare_and_get_double(*node_, "imu.gyr_cov", 1.0);
  acc_cov_ = declare_and_get_double(*node_, "imu.acc_cov", 1.0);
  imu_int_frame_ = declare_and_get_int(*node_, "imu.imu_int_frame", 3);
  imu_en_ = declare_and_get<bool>(*node_, "imu.imu_en", false);
  gravity_est_en_ = declare_and_get<bool>(*node_, "imu.gravity_est_en", true);
  ba_bg_est_en_ = declare_and_get<bool>(*node_, "imu.ba_bg_est_en", true);

  pre_->blind_ = declare_and_get_double(*node_, "preprocess.blind", 0.01);
  filter_size_surf_min_ = declare_and_get_double(*node_, "preprocess.filter_size_surf", 0.5);
  pre_->n_scans_ = declare_and_get_int(*node_, "preprocess.scan_line", 4);
  pre_->point_filter_num_ = declare_and_get_int(*node_, "preprocess.point_filter_num", 3);
  pre_->feature_enabled_ = declare_and_get<bool>(*node_, "preprocess.feature_extract_enabled", false);

  pcd_save_interval_ = declare_and_get_int(*node_, "pcd_save.interval", -1);
  pcd_save_en_ = declare_and_get<bool>(*node_, "pcd_save.pcd_save_en", false);
  pcd_save_type_ = declare_and_get_int(*node_, "pcd_save.type", 0);
  img_save_en_ = declare_and_get<bool>(*node_, "image_save.img_save_en", false);
  img_save_interval_ = declare_and_get_int(*node_, "image_save.interval", 1);

  colmap_output_en_ = declare_and_get<bool>(*node_, "pcd_save.colmap_output_en", false);
  filter_size_pcd_ = declare_and_get_double(*node_, "pcd_save.filter_size_pcd", 0.5);
  extrin_t_ = declare_and_get_double_vector(*node_, "extrin_calib.extrinsic_T", vector<double>());
  extrin_r_ = declare_and_get_double_vector(*node_, "extrin_calib.extrinsic_R", vector<double>());
  camera_extrin_t_ = declare_and_get_double_vector(*node_, "extrin_calib.Pcl", vector<double>());
  camera_extrin_r_ = declare_and_get_double_vector(*node_, "extrin_calib.Rcl", vector<double>());
  plot_time_ = declare_and_get_double(*node_, "debug.plot_time", -10);
  frame_cnt_ = declare_and_get_int(*node_, "debug.frame_cnt", 6);

  blind_rgb_points_ = declare_and_get_double(*node_, "publish.blind_rgb_points", 0.01);
  pub_scan_num_ = declare_and_get_int(*node_, "publish.pub_scan_num", 1);
  pub_effect_point_en_ = declare_and_get<bool>(*node_, "publish.pub_effect_point_en", false);
  dense_map_en_ = declare_and_get<bool>(*node_, "publish.dense_map_en", false);

  pre_->blind_sqr_ = pre_->blind_ * pre_->blind_;
}

// 装外参、加载相机模型，并把状态指针交给 VoxelMapManager 和 VioManager。
void LivMappingNode::initializeComponents() 
{
  down_size_filter_surf_.setLeafSize(filter_size_surf_min_, filter_size_surf_min_, filter_size_surf_min_);
  ext_t_ << VEC_FROM_ARRAY(extrin_t_);
  ext_r_ << MAT_FROM_ARRAY(extrin_r_);

  voxelmap_manager_->ext_t_ << VEC_FROM_ARRAY(extrin_t_);
  voxelmap_manager_->ext_r_ << MAT_FROM_ARRAY(extrin_r_);

  if (!camera_loader::load_from_node(*node_, vio_manager_->cam_)) throw std::runtime_error("Camera model not correctly specified.");

  vio_manager_->grid_size_ = grid_size_;
  vio_manager_->patch_size_ = patch_size_;
  vio_manager_->outlier_threshold_ = outlier_threshold_;
  vio_manager_->setImuToLidarExtrinsic(ext_t_, ext_r_);
  vio_manager_->setLidarToCameraExtrinsic(camera_extrin_r_, camera_extrin_t_);
  vio_manager_->state_ = &state_;
  vio_manager_->state_propagat_ = &state_propagat_;
  vio_manager_->max_iterations_ = max_iterations_;
  vio_manager_->img_point_cov_ = img_point_cov_;
  vio_manager_->normal_en_ = normal_en_;
  vio_manager_->inverse_composition_en_ = inverse_composition_en_;
  vio_manager_->raycast_en_ = raycast_en_;
  vio_manager_->grid_n_width_ = grid_n_width_;
  vio_manager_->grid_n_height_ = grid_n_height_;
  vio_manager_->patch_pyrimid_level_ = patch_pyrimid_level_;
  vio_manager_->exposure_estimate_en_ = exposure_estimate_en_;
  vio_manager_->colmap_output_en_ = colmap_output_en_;
  vio_manager_->initializeVio();

  imu_->setExtrinsic(ext_t_, ext_r_);
  imu_->setGyrCovScale(V3D(gyr_cov_, gyr_cov_, gyr_cov_));
  imu_->setAccCovScale(V3D(acc_cov_, acc_cov_, acc_cov_));
  imu_->setInvExpoCov(inv_expo_cov_);
  // yaml 里的 imu.b_gyr_cov / b_acc_cov 目前没有读入，零偏随机游走固定为 0.0001。
  imu_->setGyrBiasCov(V3D(0.0001, 0.0001, 0.0001));
  imu_->setAccBiasCov(V3D(0.0001, 0.0001, 0.0001));
  imu_->setImuInitFrameNum(imu_int_frame_);

  if (!imu_en_) imu_->disableImu();
  if (!gravity_est_en_) imu_->disableGravityEst();
  if (!ba_bg_est_en_) imu_->disableBiasEst();
  if (!exposure_estimate_en_) imu_->disableExposureEst();

  // 图像和雷达都开：LIVO。否则有 IMU 为 ONLY_LIO，再否则 ONLY_LO。
  slam_mode_ = (img_en_ && lidar_en_) ? LIVO : imu_en_ ? ONLY_LIO : ONLY_LO;
}

// 创建 runtime_log 目录，并打开调试、轨迹、COLMAP 输出文件。
void LivMappingNode::initializeFiles() 
{
  const std::string log_dir = std::string(ROOT_DIR) + "runtime_log";
  std::filesystem::create_directories(log_dir);
  if (pcd_save_en_) std::filesystem::create_directories(log_dir + "/pcd");
  if (img_save_en_) std::filesystem::create_directories(log_dir + "/image");
  if (pose_output_en_) std::filesystem::create_directories(log_dir + "/result");
  if (colmap_output_en_)
  {
    std::filesystem::create_directories(log_dir + "/Colmap/images");
    std::filesystem::create_directories(log_dir + "/Colmap/sparse/0");
  }

  if (pcd_save_en_ && colmap_output_en_)
  {
      const std::string folder_path = std::string(ROOT_DIR) + "fast_livo/scripts/colmap_output.sh";
      
      std::string chmod_command = "chmod +x " + folder_path;
      
      int chmod_ret = system(chmod_command.c_str());  
      if (chmod_ret != 0) {
          std::cerr << "Failed to set execute permissions for the script." << std::endl;
          return;
      }

      int execution_ret = system(folder_path.c_str());
      if (execution_ret != 0) {
          std::cerr << "Failed to execute the script." << std::endl;
          return;
      }
  }
  if(colmap_output_en_) fout_points_.open(std::string(ROOT_DIR) + "runtime_log/Colmap/sparse/0/points3D.txt", std::ios::out);
  if(pcd_save_en_) fout_lidar_pos_.open(std::string(ROOT_DIR) + "runtime_log/pcd/lidar_poses.txt", std::ios::out);
  if(img_save_en_) fout_visual_pos_.open(std::string(ROOT_DIR) + "runtime_log/image/image_poses.txt", std::ios::out);
  fout_pre_.open(DEBUG_FILE_DIR("mat_pre.txt"), std::ios::out);
  fout_out_.open(DEBUG_FILE_DIR("mat_out.txt"), std::ios::out);
}

// 订阅雷达 PointCloud2、IMU、图像，并创建里程计、点云、图像等发布器。
void LivMappingNode::initializeSubscribersAndPublishers()
{
  const auto sensor_qos = rclcpp::QoS(rclcpp::KeepLast(2000)).reliable();
  sub_pcl_ = node_->create_subscription<sensor_msgs::msg::PointCloud2>(
      lid_topic_, sensor_qos, std::bind(&LivMappingNode::lidarPclCbk, this, std::placeholders::_1));
  sub_imu_ = node_->create_subscription<sensor_msgs::msg::Imu>(
      imu_topic_, sensor_qos, std::bind(&LivMappingNode::imuCbk, this, std::placeholders::_1));
  sub_img_ = node_->create_subscription<sensor_msgs::msg::Image>(
      img_topic_, sensor_qos, std::bind(&LivMappingNode::imgCbk, this, std::placeholders::_1));

  pub_laser_cloud_full_res_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_registered", 100);
  pub_normal_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>("visualization_marker", 100);
  pub_sub_visual_map_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_visual_sub_map_before", 100);
  pub_laser_cloud_effect_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/cloud_effected", 100);
  pub_laser_cloud_map_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/Laser_map", 100);
  pub_odom_aft_mapped_ = node_->create_publisher<nav_msgs::msg::Odometry>("/aft_mapped_to_init", 10);
  pub_path_ = node_->create_publisher<nav_msgs::msg::Path>("/path", 10);
  plane_pub_ = node_->create_publisher<visualization_msgs::msg::Marker>("/planner_normal", 1);
  voxel_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>("/voxels", 1);
  pub_laser_cloud_dyn_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/dyn_obj", 100);
  pub_laser_cloud_dyn_rmed_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/dyn_obj_removed", 100);
  pub_laser_cloud_dyn_dbg_ = node_->create_publisher<sensor_msgs::msg::PointCloud2>("/dyn_obj_dbg_hist", 100);
  mavros_pose_publisher_ = node_->create_publisher<geometry_msgs::msg::PoseStamped>("/mavros/vision_pose/pose", 10);
  pub_image_ = image_transport::create_publisher(node_.get(), "/rgb_img");
  pub_imu_prop_odom_ = node_->create_publisher<nav_msgs::msg::Odometry>("/LIVO2/imu_propagate", 10000);
  imu_prop_timer_ = rclcpp::create_timer(node_, node_->get_clock(), std::chrono::milliseconds(4),
                                        std::bind(&LivMappingNode::imuPropCallback, this));
  voxelmap_manager_->voxel_map_pub_ = node_->create_publisher<visualization_msgs::msg::MarkerArray>("/planes", 10000);
}

void LivMappingNode::handleFirstFrame() 
{
  if (!is_first_frame_)
  {
    first_lidar_time_ = lidar_measures_.last_lio_update_time;
    imu_->first_lidar_time_ = first_lidar_time_; // 仅用于 IMU 调试日志的时间原点
    is_first_frame_ = true;
    cout << "FIRST LIDAR FRAME!" << endl;
  }
}

// IMU 初始化结束后做一次：把估计重力转到世界系 (0,0,-1)，位姿、速度一起转。
void LivMappingNode::gravityAlignment() 
{
  if (!imu_->imu_need_init_ && !gravity_align_finished_) 
  {
    std::cout << "Gravity Alignment Starts" << std::endl;
    V3D ez(0, 0, -1), gz(state_.gravity);
    Quaterniond g_q_i0 = Quaterniond::FromTwoVectors(gz, ez);
    M3D g_r_i0 = g_q_i0.toRotationMatrix();

    state_.pos_end = g_r_i0 * state_.pos_end;
    state_.rot_end = g_r_i0 * state_.rot_end;
    state_.vel_end = g_r_i0 * state_.vel_end;
    state_.gravity = g_r_i0 * state_.gravity;
    gravity_align_finished_ = true;
    std::cout << "Gravity Alignment Finished" << std::endl;
  }
}

// 预测步。state_propagat_ 留给迭代更新里的 (x_prop ⊖ x) 项。
void LivMappingNode::processImu() 
{
  imu_->process(lidar_measures_, state_, feats_undistort_);

  if (gravity_align_en_) gravityAlignment();

  state_propagat_ = state_;
  voxelmap_manager_->state_ = state_;
  voxelmap_manager_->feats_undistort_ = feats_undistort_;

  // double t_prop = omp_get_wtime();

  // std::cout << "[ Mapping ] feats_undistort: " << feats_undistort->size() << std::endl;
  // std::cout << "[ Mapping ] predict cov: " << _state.cov_.diagonal().transpose() << std::endl;
  // std::cout << "[ Mapping ] predict sta: " << state_propagat.pos_end.transpose() << state_propagat.vel_end.transpose() << std::endl;
}

// 按本拍测量类型进入 VIO 或 LIO。ONLY_LO 也走 handleLio。
void LivMappingNode::stateEstimationAndMapping() 
{
  switch (lidar_measures_.lio_vio_flg) 
  {
    case VIO:
      handleVio();
      break;
    case LIO:
    case LO:
      handleLio();
      break;
  }
}

// VIO：用上一拍 LIO 留下的世界系点 pv_list_ 和当前图像做直接法更新。没有点则跳过。
void LivMappingNode::handleVio() 
{
  euler_cur_ = rot_m_to_euler(state_.rot_end);
  fout_pre_ << std::setw(20) << lidar_measures_.last_lio_update_time - first_lidar_time_ << " " << euler_cur_.transpose() * 57.3 << " "
            << state_.pos_end.transpose() << " " << state_.vel_end.transpose() << " " << state_.bias_g.transpose() << " "
            << state_.bias_a.transpose() << " " << V3D(state_.inv_expo_time, 0, 0).transpose() << std::endl;
    
  if (pcl_w_wait_pub_->empty() || (pcl_w_wait_pub_ == nullptr)) 
  {
    std::cout << "[ VIO ] No point!!!" << std::endl;
    return;
  }
    
  std::cout << "[ VIO ] Raw feature num: " << pcl_w_wait_pub_->points.size() << std::endl;

  if (fabs((lidar_measures_.last_lio_update_time - first_lidar_time_) - plot_time_) < (frame_cnt_ / 2 * 0.1)) 
  {
    vio_manager_->plot_flag_ = true;
  } 
  else 
  {
    vio_manager_->plot_flag_ = false;
  }

  vio_manager_->processFrame(lidar_measures_.measures.back().img, pv_list_, voxelmap_manager_->voxel_map_, lidar_measures_.last_lio_update_time - first_lidar_time_);

  if (imu_prop_enable_) 
  {
    ekf_finish_once_ = true;
    latest_ekf_state_ = state_;
    latest_ekf_time_ = lidar_measures_.last_lio_update_time;
    state_update_flg_ = true;
  }

  // int size_sub_map = vio_manager->visual_sub_map_cur.size();
  // visual_sub_map->reserve(size_sub_map);
  // for (int i = 0; i < size_sub_map; i++) 
  // {
  //   PointType temp_map;
  //   temp_map.x = vio_manager->visual_sub_map_cur[i]->pos_[0];
  //   temp_map.y = vio_manager->visual_sub_map_cur[i]->pos_[1];
  //   temp_map.z = vio_manager->visual_sub_map_cur[i]->pos_[2];
  //   temp_map.intensity = 0.;
  //   visual_sub_map->push_back(temp_map);
  // }

  publishFrameWorld(pub_laser_cloud_full_res_, vio_manager_);
  publishImgRgb(pub_image_, vio_manager_);

  euler_cur_ = rot_m_to_euler(state_.rot_end);
  fout_out_ << std::setw(20) << lidar_measures_.last_lio_update_time - first_lidar_time_ << " " << euler_cur_.transpose() * 57.3 << " "
            << state_.pos_end.transpose() << " " << state_.vel_end.transpose() << " " << state_.bias_g.transpose() << " "
            << state_.bias_a.transpose() << " " << V3D(state_.inv_expo_time, 0, 0).transpose() << " " << feats_undistort_->points.size() << std::endl;
}

// LIO：降采样 → 首帧建体素地图 → 迭代点到面更新 → 用更新后的位姿刷新点协方差并写入地图。
void LivMappingNode::handleLio() 
{    
  euler_cur_ = rot_m_to_euler(state_.rot_end);
  fout_pre_ << setw(20) << lidar_measures_.last_lio_update_time - first_lidar_time_ << " " << euler_cur_.transpose() * 57.3 << " "
           << state_.pos_end.transpose() << " " << state_.vel_end.transpose() << " " << state_.bias_g.transpose() << " "
           << state_.bias_a.transpose() << " " << V3D(state_.inv_expo_time, 0, 0).transpose() << endl;
           
  if (feats_undistort_->empty() || (feats_undistort_ == nullptr)) 
  {
    std::cout << "[ LIO ]: No point!!!" << std::endl;
    return;
  }

  double t0 = omp_get_wtime();

  down_size_filter_surf_.setInputCloud(feats_undistort_);
  down_size_filter_surf_.filter(*feats_down_body_);
  
  double t_down = omp_get_wtime();

  feats_down_size_ = feats_down_body_->points.size();
  voxelmap_manager_->feats_down_body_ = feats_down_body_;
  transformLidar(state_.rot_end, state_.pos_end, feats_down_body_, feats_down_world_);
  voxelmap_manager_->feats_down_world_ = feats_down_world_;
  voxelmap_manager_->feats_down_size_ = feats_down_size_;
  
  // 第一帧有效扫描先建体素地图，随后仍会做一次匹配更新。
  if (!lidar_map_inited_) 
  {
    lidar_map_inited_ = true;
    voxelmap_manager_->buildVoxelMap();
  }

  double t1 = omp_get_wtime();

  voxelmap_manager_->stateEstimation(state_propagat_);
  state_ = voxelmap_manager_->state_;
  pv_list_ = voxelmap_manager_->pv_list_;

  double t2 = omp_get_wtime();

  if (imu_prop_enable_) 
  {
    ekf_finish_once_ = true;
    latest_ekf_state_ = state_;
    latest_ekf_time_ = lidar_measures_.last_lio_update_time;
    state_update_flg_ = true;
  }

  if (pose_output_en_) 
  {
    static bool pos_opend = false;
    static int ocount = 0;
    std::ofstream out_file, evo_file;
    if (!pos_opend) 
    {
      evo_file.open(std::string(ROOT_DIR) + "runtime_log/result/" + seq_name_ + ".txt", std::ios::out);
      pos_opend = true;
      if (!evo_file.is_open()) ROS_ERROR("open fail\n");
    } 
    else 
    {
      evo_file.open(std::string(ROOT_DIR) + "runtime_log/result/" + seq_name_ + ".txt", std::ios::app);
      if (!evo_file.is_open()) ROS_ERROR("open fail\n");
    }
    Eigen::Matrix4d out_t;
    Eigen::Quaterniond q(state_.rot_end);
    evo_file << std::fixed;
    evo_file << lidar_measures_.last_lio_update_time << " " << state_.pos_end[0] << " " << state_.pos_end[1] << " " << state_.pos_end[2] << " "
            << q.x() << " " << q.y() << " " << q.z() << " " << q.w() << std::endl;
  }
  
  euler_cur_ = rot_m_to_euler(state_.rot_end);
  geo_quat_ = quaternion_from_rpy(euler_cur_(0), euler_cur_(1), euler_cur_(2));
  publishOdometry(pub_odom_aft_mapped_);

  double t3 = omp_get_wtime();

  PointCloudXYZI::Ptr world_lidar(new PointCloudXYZI());
  transformLidar(state_.rot_end, state_.pos_end, feats_down_body_, world_lidar);
  for (size_t i = 0; i < world_lidar->points.size(); i++) 
  {
    voxelmap_manager_->pv_list_[i].point_w << world_lidar->points[i].x, world_lidar->points[i].y, world_lidar->points[i].z;
    M3D point_crossmat = voxelmap_manager_->cross_mat_list_[i];
    M3D var = voxelmap_manager_->body_cov_list_[i];
    // 世界系点协方差 = 旋转后的测量噪声 + 姿态不确定度 + 位置不确定度。
    var = (state_.rot_end * ext_r_) * var * (state_.rot_end * ext_r_).transpose() +
          (-point_crossmat) * state_.cov.block<3, 3>(0, 0) * (-point_crossmat).transpose() + state_.cov.block<3, 3>(3, 3);
    voxelmap_manager_->pv_list_[i].var = var;
  }
  voxelmap_manager_->updateVoxelMap(voxelmap_manager_->pv_list_);
  std::cout << "[ LIO ] Update Voxel Map" << std::endl;
  pv_list_ = voxelmap_manager_->pv_list_;
  
  double t4 = omp_get_wtime();

  if(voxelmap_manager_->config_setting_.map_sliding_en)
  {
    voxelmap_manager_->mapSliding();
  }
  
  PointCloudXYZI::Ptr laser_cloud_full_res(dense_map_en_ ? feats_undistort_ : feats_down_body_);
  int size = laser_cloud_full_res->points.size();
  PointCloudXYZI::Ptr laser_cloud_world(new PointCloudXYZI(size, 1));

  for (int i = 0; i < size; i++) 
  {
    rgbPointBodyToWorld(&laser_cloud_full_res->points[i], &laser_cloud_world->points[i]);
  }
  *pcl_w_wait_pub_ = *laser_cloud_world;

  publishFrameWorld(pub_laser_cloud_full_res_, vio_manager_);
  if (pub_effect_point_en_) publishEffectWorld(pub_laser_cloud_effect_, voxelmap_manager_->ptpl_list_);
  if (voxelmap_manager_->config_setting_.is_pub_plane_map) voxelmap_manager_->pubVoxelMap();
  publishPath(pub_path_);
  publishMavros(mavros_pose_publisher_);

  frame_num_++;
  aver_time_consu_ = aver_time_consu_ * (frame_num_ - 1) / frame_num_ + (t4 - t0) / frame_num_;

  // aver_time_icp = aver_time_icp * (frame_num - 1) / frame_num + (t2 - t1) / frame_num;
  // aver_time_map_inre = aver_time_map_inre * (frame_num - 1) / frame_num + (t4 - t3) / frame_num;
  // aver_time_solve = aver_time_solve * (frame_num - 1) / frame_num + (solve_time) / frame_num;
  // aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1) / frame_num + solve_const_H_time / frame_num;
  // printf("[ mapping time ]: per scan: propagation %0.6f downsample: %0.6f match: %0.6f solve: %0.6f  ICP: %0.6f  map incre: %0.6f total: %0.6f \n"
  //         "[ mapping time ]: average: icp: %0.6f construct H: %0.6f, total: %0.6f \n",
  //         t_prop - t0, t1 - t_prop, match_time, solve_time, t3 - t1, t5 - t3, t5 - t0, aver_time_icp, aver_time_const_H_time, aver_time_consu);

  // printf("\033[1;36m[ LIO mapping time ]: current scan: icp: %0.6f secs, map incre: %0.6f secs, total: %0.6f secs.\033[0m\n"
  //         "\033[1;36m[ LIO mapping time ]: average: icp: %0.6f secs, map incre: %0.6f secs, total: %0.6f secs.\033[0m\n",
  //         t2 - t1, t4 - t3, t4 - t0, aver_time_icp, aver_time_map_inre, aver_time_consu);
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;34m|                         LIO Mapping Time                    |\033[0m\n");
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;34m| %-29s | %-27s |\033[0m\n", "Algorithm Stage", "Time (secs)");
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "DownSample", t_down - t0);
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "ICP", t2 - t1);
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "updateVoxelMap", t4 - t3);
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "Current Total Time", t4 - t0);
  printf("\033[1;36m| %-29s | %-27f |\033[0m\n", "Average Total Time", aver_time_consu_);
  printf("\033[1;34m+-------------------------------------------------------------+\033[0m\n");

  euler_cur_ = rot_m_to_euler(state_.rot_end);
  fout_out_ << std::setw(20) << lidar_measures_.last_lio_update_time - first_lidar_time_ << " " << euler_cur_.transpose() * 57.3 << " "
            << state_.pos_end.transpose() << " " << state_.vel_end.transpose() << " " << state_.bias_g.transpose() << " "
            << state_.bias_a.transpose() << " " << V3D(state_.inv_expo_time, 0, 0).transpose() << " " << feats_undistort_->points.size() << std::endl;
}

// 主循环：收消息 → 同步一包 → IMU 传播 → LIO 或 VIO 更新。同步失败则空转等待。
void LivMappingNode::run()
{
  rclcpp::WallRate rate(5000);
  while (rclcpp::ok())
  {
    rclcpp::spin_some(node_);
    if (!syncPackages(lidar_measures_))
    {
      rate.sleep();
      continue;
    }
    handleFirstFrame();

    processImu();

    stateEstimationAndMapping();
  }
  savePcd();
}

// 高频里程计用的单步 IMU 积分。只推进名义状态，不改协方差。
void LivMappingNode::propImuOnce(FilterState &imu_prop_state, const double dt, V3D acc_avr, V3D angvel_avr)
{
  double mean_acc_norm = imu_->imu_mean_acc_norm_;
  acc_avr = acc_avr * G_m_s2 / mean_acc_norm - imu_prop_state.bias_a;
  angvel_avr -= imu_prop_state.bias_g;

  M3D Exp_f = exp_so3(angvel_avr, dt);
  // 姿态右乘 Exp(ω dt)。
  imu_prop_state.rot_end = imu_prop_state.rot_end * Exp_f;

  // 比力转到世界系后加上重力。
  V3D acc_imu = imu_prop_state.rot_end * acc_avr + V3D(imu_prop_state.gravity[0], imu_prop_state.gravity[1], imu_prop_state.gravity[2]);

  // 位置按匀加速积分。
  imu_prop_state.pos_end = imu_prop_state.pos_end + imu_prop_state.vel_end * dt + 0.5 * acc_imu * dt * dt;

  // 速度积分。
  imu_prop_state.vel_end = imu_prop_state.vel_end + acc_imu * dt;
}

void LivMappingNode::imuPropCallback()
{
  if (imu_->imu_need_init_ || !new_imu_ || !ekf_finish_once_) { return; }
  mtx_buffer_imu_prop_.lock();
  new_imu_ = false; // 控制propagate频率和IMU频率一致
  if (imu_prop_enable_ && !prop_imu_buffer_.empty())
  {
    static double last_t_from_lidar_end_time = 0;
    if (state_update_flg_)
    {
      imu_propagate_ = latest_ekf_state_;
      // 丢掉早于最近一次 EKF 更新的 IMU。
      while ((!prop_imu_buffer_.empty() && stamp_to_sec(prop_imu_buffer_.front().header.stamp) < latest_ekf_time_))
      {
        prop_imu_buffer_.pop_front();
      }
      last_t_from_lidar_end_time = 0;
      for (int i = 0; i < prop_imu_buffer_.size(); i++)
      {
        double t_from_lidar_end_time = stamp_to_sec(prop_imu_buffer_[i].header.stamp) - latest_ekf_time_;
        double dt = t_from_lidar_end_time - last_t_from_lidar_end_time;
        // cout << "prop dt" << dt << ", " << t_from_lidar_end_time << ", " << last_t_from_lidar_end_time << endl;
        V3D acc_imu(prop_imu_buffer_[i].linear_acceleration.x, prop_imu_buffer_[i].linear_acceleration.y, prop_imu_buffer_[i].linear_acceleration.z);
        V3D omg_imu(prop_imu_buffer_[i].angular_velocity.x, prop_imu_buffer_[i].angular_velocity.y, prop_imu_buffer_[i].angular_velocity.z);
        propImuOnce(imu_propagate_, dt, acc_imu, omg_imu);
        last_t_from_lidar_end_time = t_from_lidar_end_time;
      }
      state_update_flg_ = false;
    }
    else
    {
      V3D acc_imu(newest_imu_.linear_acceleration.x, newest_imu_.linear_acceleration.y, newest_imu_.linear_acceleration.z);
      V3D omg_imu(newest_imu_.angular_velocity.x, newest_imu_.angular_velocity.y, newest_imu_.angular_velocity.z);
      double t_from_lidar_end_time = stamp_to_sec(newest_imu_.header.stamp) - latest_ekf_time_;
      double dt = t_from_lidar_end_time - last_t_from_lidar_end_time;
      propImuOnce(imu_propagate_, dt, acc_imu, omg_imu);
      last_t_from_lidar_end_time = t_from_lidar_end_time;
    }

    V3D posi, vel_i;
    Eigen::Quaterniond q;
    posi = imu_propagate_.pos_end;
    vel_i = imu_propagate_.vel_end;
    q = Eigen::Quaterniond(imu_propagate_.rot_end);
    imu_prop_odom_.header.frame_id = "world";
    imu_prop_odom_.header.stamp = newest_imu_.header.stamp;
    imu_prop_odom_.pose.pose.position.x = posi.x();
    imu_prop_odom_.pose.pose.position.y = posi.y();
    imu_prop_odom_.pose.pose.position.z = posi.z();
    imu_prop_odom_.pose.pose.orientation.w = q.w();
    imu_prop_odom_.pose.pose.orientation.x = q.x();
    imu_prop_odom_.pose.pose.orientation.y = q.y();
    imu_prop_odom_.pose.pose.orientation.z = q.z();
    imu_prop_odom_.twist.twist.linear.x = vel_i.x();
    imu_prop_odom_.twist.twist.linear.y = vel_i.y();
    imu_prop_odom_.twist.twist.linear.z = vel_i.z();
    pub_imu_prop_odom_->publish(imu_prop_odom_);
  }
  mtx_buffer_imu_prop_.unlock();
}

void LivMappingNode::transformLidar(const Eigen::Matrix3d rot, const Eigen::Vector3d t, const PointCloudXYZI::Ptr &input_cloud, PointCloudXYZI::Ptr &trans_cloud)
{
  PointCloudXYZI().swap(*trans_cloud);
  trans_cloud->reserve(input_cloud->size());
  for (size_t i = 0; i < input_cloud->size(); i++)
  {
    pcl::PointXYZINormal p_c = input_cloud->points[i];
    Eigen::Vector3d p(p_c.x, p_c.y, p_c.z);
    p = (rot * (ext_r_ * p + ext_t_) + t);
    PointType pi;
    pi.x = p(0);
    pi.y = p(1);
    pi.z = p(2);
    pi.intensity = p_c.intensity;
    trans_cloud->points.push_back(pi);
  }
}

void LivMappingNode::pointBodyToWorld(const PointType &pi, PointType &po)
{
  V3D p_body(pi.x, pi.y, pi.z);
  V3D p_global(state_.rot_end * (ext_r_ * p_body + ext_t_) + state_.pos_end);
  po.x = p_global(0);
  po.y = p_global(1);
  po.z = p_global(2);
  po.intensity = pi.intensity;
}

template <typename T> void LivMappingNode::pointBodyToWorld(const Matrix<T, 3, 1> &pi, Matrix<T, 3, 1> &po)
{
  V3D p_body(pi[0], pi[1], pi[2]);
  V3D p_global(state_.rot_end * (ext_r_ * p_body + ext_t_) + state_.pos_end);
  po[0] = p_global(0);
  po[1] = p_global(1);
  po[2] = p_global(2);
}

template <typename T> Matrix<T, 3, 1> LivMappingNode::pointBodyToWorld(const Matrix<T, 3, 1> &pi)
{
  V3D p(pi[0], pi[1], pi[2]);
  p = (state_.rot_end * (ext_r_ * p + ext_t_) + state_.pos_end);
  Matrix<T, 3, 1> po(p[0], p[1], p[2]);
  return po;
}

void LivMappingNode::rgbPointBodyToWorld(PointType const *const pi, PointType *const po)
{
  V3D p_body(pi->x, pi->y, pi->z);
  V3D p_global(state_.rot_end * (ext_r_ * p_body + ext_t_) + state_.pos_end);
  po->x = p_global(0);
  po->y = p_global(1);
  po->z = p_global(2);
  po->intensity = pi->intensity;
}

void LivMappingNode::rgbPointBodyLidarToImu(PointType const *const pi, PointType *const po)
{
  V3D p_body_lidar(pi->x, pi->y, pi->z);
  V3D p_body_imu(ext_r_ * p_body_lidar + ext_t_);

  po->x = p_body_imu(0);
  po->y = p_body_imu(1);
  po->z = p_body_imu(2);
  po->intensity = pi->intensity;
}

