#include "lidar_inertial_odometry.hpp"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <iostream>
#include <iomanip>

#include <omp.h>
#include <pcl/io/pcd_io.h>

#include "common_define.h"
#include <utils/so3_math.h>

LidarInertialOdometry *LidarInertialOdometry::active_ = nullptr;

LidarInertialOdometry::LidarInertialOdometry(const Options &options)
  : options_(options),
    x_axis_point_body_(LIDAR_SP_LEN, 0.0, 0.0),
    x_axis_point_world_(LIDAR_SP_LEN, 0.0, 0.0),
    lidar_t_wrt_imu_(Zero3d),
    lidar_r_wrt_imu_(Eye3d),
    pointcloud_process_(new PointcloudProcess()),
    p_imu_(new ImuProcess())
{
  active_ = this;
  runtime_pos_log_ = options.runtime_pos_log;
  extrinsic_estimation_enable_ = options.extrinsic_estimation_enable;
  pcd_save_enable_ = options.pcd_save_enable;
  dense_publish_enable_ = options.dense_publish_enable;
  time_sync_enable_ = options.time_sync_enable;
  time_diff_lidar_to_imu_ = options.time_diff_lidar_to_imu;
  filter_size_corner_min_ = options.filter_size_corner;
  filter_size_surf_min_ = options.filter_size_surf;
  filter_size_map_min_ = options.filter_size_map;
  cube_len_ = options.cube_len;
  det_range_ = options.det_range;
  map_file_path_ = options.map_file_path;

  feats_from_map_.reset(new PointCloudXYZI());
  feats_undistort_.reset(new PointCloudXYZI());
  feats_down_body_.reset(new PointCloudXYZI());
  feats_down_world_.reset(new PointCloudXYZI());
  normvec_.reset(new PointCloudXYZI(100000, 1));
  laser_cloud_ori_.reset(new PointCloudXYZI(100000, 1));
  corr_normvect_.reset(new PointCloudXYZI(100000, 1));
  feats_array_.reset(new PointCloudXYZI());
  pcl_wait_pub_.reset(new PointCloudXYZI());
  pcl_wait_save_.reset(new PointCloudXYZI());

  pointcloud_process_->blind_ = options.blind;
  pointcloud_process_->n_scans_ = options.scan_line;
  pointcloud_process_->point_filter_num_ = options.point_filter_num;
  pointcloud_process_->feature_enabled_ = options.feature_extract_enable;

  fov_deg_full_ = (options.fov_deg + 10.0) > 179.9 ? 179.9 : (options.fov_deg + 10.0);
  half_fov_cos_ = std::cos((fov_deg_full_) * 0.5 * PI_M / 180.0);

  memset(point_selected_surf_, true, sizeof(point_selected_surf_));
  memset(res_last_, -1000.0f, sizeof(res_last_));
  down_size_filter_surf_.setLeafSize(filter_size_surf_min_, filter_size_surf_min_, filter_size_surf_min_);
  down_size_filter_map_.setLeafSize(filter_size_map_min_, filter_size_map_min_, filter_size_map_min_);

  lidar_t_wrt_imu_ << VEC_FROM_ARRAY(options.extrin_t);
  lidar_r_wrt_imu_ << MAT_FROM_ARRAY(options.extrin_r);
  p_imu_->setExtrinsic(lidar_t_wrt_imu_, lidar_r_wrt_imu_);
  p_imu_->setGyrCov(V3D(options.gyr_cov, options.gyr_cov, options.gyr_cov));
  p_imu_->setAccCov(V3D(options.acc_cov, options.acc_cov, options.acc_cov));
  p_imu_->setGyrBiasCov(V3D(options.b_gyr_cov, options.b_gyr_cov, options.b_gyr_cov));
  p_imu_->setAccBiasCov(V3D(options.b_acc_cov, options.b_acc_cov, options.b_acc_cov));

  std::fill(epsi_, epsi_ + 23, 0.001);
  kf_.initDynShare(getF, dfDx, dfDw, &LidarInertialOdometry::shareModel, options.num_max_iterations, epsi_);

  fp_ = fopen((root_dir_ + "/runtime_log/pos_log.txt").c_str(), "w");
  fout_pre_.open(DEBUG_FILE_DIR("mat_pre.txt"), std::ios::out);
  fout_out_.open(DEBUG_FILE_DIR("mat_out.txt"), std::ios::out);
  fout_dbg_.open(DEBUG_FILE_DIR("dbg.txt"), std::ios::out);
  if (fout_pre_ && fout_out_)
    std::cout << "~~~~" << ROOT_DIR << " file opened" << std::endl;
  else
    std::cout << "~~~~" << ROOT_DIR << " doesn't exist" << std::endl;
}

LidarInertialOdometry::~LidarInertialOdometry()
{
  fout_out_.close();
  fout_pre_.close();
  if (fp_ != nullptr) fclose(fp_);
  if (active_ == this) active_ = nullptr;
}

void LidarInertialOdometry::shareModel(StateIkfom &s, esekfom::DynShareDataStruct<double> &ekfom_data)
{
  active_->matchAndFill(s, ekfom_data);
}

void LidarInertialOdometry::pointBodyToWorld(PointType const * const pi, PointType * const po) const
{
  V3D p_body(pi->x, pi->y, pi->z);
  V3D p_global(state_point_.rot_ * (state_point_.offset_r_l_i_ * p_body + state_point_.offset_t_l_i_) + state_point_.pos_);
  po->x = p_global(0);
  po->y = p_global(1);
  po->z = p_global(2);
  po->intensity = pi->intensity;
}

void LidarInertialOdometry::rgbPointBodyToWorld(PointType const * const pi, PointType * const po) const
{
  pointBodyToWorld(pi, po);
}

void LidarInertialOdometry::rgbPointBodyLidarToImu(PointType const * const pi, PointType * const po) const
{
  V3D p_body_lidar(pi->x, pi->y, pi->z);
  V3D p_body_imu(state_point_.offset_r_l_i_ * p_body_lidar + state_point_.offset_t_l_i_);
  po->x = p_body_imu(0);
  po->y = p_body_imu(1);
  po->z = p_body_imu(2);
  po->intensity = pi->intensity;
}

void LidarInertialOdometry::pointsCacheCollect()
{
  PointVector points_history;
  ikdtree_.acquireRemovedPoints(points_history);
}

void LidarInertialOdometry::lasermapFovSegment()
{
  cub_needrm_.clear();
  kdtree_delete_counter_ = 0;
  kdtree_delete_time_ = 0.0;
  pointBodyToWorld(x_axis_point_body_, x_axis_point_world_);
  V3D pos_lid = pos_lid_;
  if (!localmap_initialized_)
  {
    for (int i = 0; i < 3; i++)
    {
      local_map_points_.vertex_min[i] = pos_lid(i) - cube_len_ / 2.0;
      local_map_points_.vertex_max[i] = pos_lid(i) + cube_len_ / 2.0;
    }
    localmap_initialized_ = true;
    return;
  }
  float dist_to_map_edge[3][2];
  bool need_move = false;
  for (int i = 0; i < 3; i++)
  {
    dist_to_map_edge[i][0] = fabs(pos_lid(i) - local_map_points_.vertex_min[i]);
    dist_to_map_edge[i][1] = fabs(pos_lid(i) - local_map_points_.vertex_max[i]);
    if (dist_to_map_edge[i][0] <= kMoveThreshold * det_range_ || dist_to_map_edge[i][1] <= kMoveThreshold * det_range_)
      need_move = true;
  }
  if (!need_move) return;
  ikd::BoxPointType new_local_map_points = local_map_points_;
  ikd::BoxPointType tmp_boxpoints;
  float mov_dist = std::max((cube_len_ - 2.0 * kMoveThreshold * det_range_) * 0.5 * 0.9, double(det_range_ * (kMoveThreshold - 1)));
  for (int i = 0; i < 3; i++)
  {
    tmp_boxpoints = local_map_points_;
    if (dist_to_map_edge[i][0] <= kMoveThreshold * det_range_)
    {
      new_local_map_points.vertex_max[i] -= mov_dist;
      new_local_map_points.vertex_min[i] -= mov_dist;
      tmp_boxpoints.vertex_min[i] = local_map_points_.vertex_max[i] - mov_dist;
      cub_needrm_.push_back(tmp_boxpoints);
    }
    else if (dist_to_map_edge[i][1] <= kMoveThreshold * det_range_)
    {
      new_local_map_points.vertex_max[i] += mov_dist;
      new_local_map_points.vertex_min[i] += mov_dist;
      tmp_boxpoints.vertex_max[i] = local_map_points_.vertex_min[i] + mov_dist;
      cub_needrm_.push_back(tmp_boxpoints);
    }
  }
  local_map_points_ = new_local_map_points;

  pointsCacheCollect();
  double delete_begin = omp_get_wtime();
  if (cub_needrm_.size() > 0) kdtree_delete_counter_ = ikdtree_.deletePointBoxes(cub_needrm_);
  kdtree_delete_time_ = omp_get_wtime() - delete_begin;
}

void LidarInertialOdometry::pushLidar(const sensor_msgs::msg::PointCloud2::UniquePtr &msg)
{
  mtx_buffer_.lock();
  scan_count_++;
  double cur_time = stamp_to_sec(msg->header.stamp);
  double preprocess_start_time = omp_get_wtime();
  if (!is_first_lidar_ && cur_time < last_timestamp_lidar_)
  {
    std::cerr << "lidar loop back, clear buffer" << std::endl;
    lidar_buffer_.clear();
  }
  if (is_first_lidar_) is_first_lidar_ = false;
  last_timestamp_lidar_ = cur_time;

  if (!time_sync_enable_ && std::abs(last_timestamp_imu_ - last_timestamp_lidar_) > 10.0 && !imu_buffer_.empty() && !lidar_buffer_.empty())
  {
    printf("IMU and LiDAR not Synced, IMU time: %lf, lidar header time: %lf \n", last_timestamp_imu_, last_timestamp_lidar_);
  }

  if (time_sync_enable_ && !timediff_set_flg_ && std::abs(last_timestamp_lidar_ - last_timestamp_imu_) > 1 && !imu_buffer_.empty())
  {
    timediff_set_flg_ = true;
    timediff_lidar_wrt_imu_ = last_timestamp_lidar_ + 0.1 - last_timestamp_imu_;
    printf("Self sync IMU and LiDAR, time diff is %.10lf \n", timediff_lidar_wrt_imu_);
  }

  PointCloudXYZI::Ptr ptr(new PointCloudXYZI());
  pointcloud_process_->process(msg, ptr);
  lidar_buffer_.push_back(ptr);
  time_buffer_.push_back(last_timestamp_lidar_);
  s_plot11_[scan_count_] = omp_get_wtime() - preprocess_start_time;
  mtx_buffer_.unlock();
  sig_buffer_.notify_all();
}

void LidarInertialOdometry::pushImu(const sensor_msgs::msg::Imu::UniquePtr &msg_in)
{
  publish_count_++;
  sensor_msgs::msg::Imu::SharedPtr msg(new sensor_msgs::msg::Imu(*msg_in));
  msg->header.stamp = stamp_to_ros_time(stamp_to_sec(msg_in->header.stamp) - time_diff_lidar_to_imu_);
  if (std::abs(timediff_lidar_wrt_imu_) > 0.1 && time_sync_enable_)
  {
    msg->header.stamp = rclcpp::Time(timediff_lidar_wrt_imu_ + stamp_to_sec(msg_in->header.stamp));
  }

  double timestamp = stamp_to_sec(msg->header.stamp);
  mtx_buffer_.lock();
  if (timestamp < last_timestamp_imu_)
  {
    std::cerr << "lidar loop back, clear buffer" << std::endl;
    imu_buffer_.clear();
  }
  last_timestamp_imu_ = timestamp;
  imu_buffer_.push_back(msg);
  mtx_buffer_.unlock();
  sig_buffer_.notify_all();
}

bool LidarInertialOdometry::syncPackages(MeasureGroup &meas)
{
  if (lidar_buffer_.empty() || imu_buffer_.empty()) return false;

  if (!lidar_pushed_)
  {
    meas.lidar_ = lidar_buffer_.front();
    meas.lidar_beg_time_ = time_buffer_.front();
    if (meas.lidar_->points.size() <= 1)
    {
      lidar_end_time_ = meas.lidar_beg_time_ + lidar_mean_scantime_;
      std::cerr << "Too few input point cloud!\n";
    }
    else if (meas.lidar_->points.back().curvature / double(1000) < 0.5 * lidar_mean_scantime_)
    {
      lidar_end_time_ = meas.lidar_beg_time_ + lidar_mean_scantime_;
    }
    else
    {
      scan_num_++;
      lidar_end_time_ = meas.lidar_beg_time_ + meas.lidar_->points.back().curvature / double(1000);
      lidar_mean_scantime_ += (meas.lidar_->points.back().curvature / double(1000) - lidar_mean_scantime_) / scan_num_;
    }
    meas.lidar_end_time_ = lidar_end_time_;
    lidar_pushed_ = true;
  }

  if (last_timestamp_imu_ < lidar_end_time_) return false;

  double imu_time = stamp_to_sec(imu_buffer_.front()->header.stamp);
  meas.imu_.clear();
  while ((!imu_buffer_.empty()) && (imu_time < lidar_end_time_))
  {
    imu_time = stamp_to_sec(imu_buffer_.front()->header.stamp);
    if (imu_time > lidar_end_time_) break;
    meas.imu_.push_back(imu_buffer_.front());
    imu_buffer_.pop_front();
  }

  lidar_buffer_.pop_front();
  time_buffer_.pop_front();
  lidar_pushed_ = false;
  return true;
}

void LidarInertialOdometry::mapIncremental()
{
  PointVector point_to_add;
  PointVector point_no_need_downsample;
  point_to_add.reserve(feats_down_size_);
  point_no_need_downsample.reserve(feats_down_size_);
  for (int i = 0; i < feats_down_size_; i++)
  {
    pointBodyToWorld(&(feats_down_body_->points[i]), &(feats_down_world_->points[i]));
    if (!nearest_points_[i].empty() && flg_ekf_inited_)
    {
      const PointVector &points_near = nearest_points_[i];
      bool need_add = true;
      PointType mid_point;
      mid_point.x = floor(feats_down_world_->points[i].x / filter_size_map_min_) * filter_size_map_min_ + 0.5 * filter_size_map_min_;
      mid_point.y = floor(feats_down_world_->points[i].y / filter_size_map_min_) * filter_size_map_min_ + 0.5 * filter_size_map_min_;
      mid_point.z = floor(feats_down_world_->points[i].z / filter_size_map_min_) * filter_size_map_min_ + 0.5 * filter_size_map_min_;
      float dist = calc_dist(feats_down_world_->points[i], mid_point);
      if (fabs(points_near[0].x - mid_point.x) > 0.5 * filter_size_map_min_ &&
          fabs(points_near[0].y - mid_point.y) > 0.5 * filter_size_map_min_ &&
          fabs(points_near[0].z - mid_point.z) > 0.5 * filter_size_map_min_)
      {
        point_no_need_downsample.push_back(feats_down_world_->points[i]);
        continue;
      }
      for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i++)
      {
        if (points_near.size() < NUM_MATCH_POINTS) break;
        if (calc_dist(points_near[readd_i], mid_point) < dist)
        {
          need_add = false;
          break;
        }
      }
      if (need_add) point_to_add.push_back(feats_down_world_->points[i]);
    }
    else
    {
      point_to_add.push_back(feats_down_world_->points[i]);
    }
  }

  double st_time = omp_get_wtime();
  add_point_size_ = ikdtree_.addPoints(point_to_add, true);
  ikdtree_.addPoints(point_no_need_downsample, false);
  add_point_size_ = point_to_add.size() + point_no_need_downsample.size();
  kdtree_incremental_time_ = omp_get_wtime() - st_time;
}

void LidarInertialOdometry::dumpLioStateToLog(FILE *log_file) const
{
  V3D rot_ang(log_so3(state_point_.rot_.toRotationMatrix()));
  fprintf(log_file, "%lf ", measures_.lidar_beg_time_ - first_lidar_time_);
  fprintf(log_file, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));
  fprintf(log_file, "%lf %lf %lf ", state_point_.pos_(0), state_point_.pos_(1), state_point_.pos_(2));
  fprintf(log_file, "%lf %lf %lf ", 0.0, 0.0, 0.0);
  fprintf(log_file, "%lf %lf %lf ", state_point_.vel_(0), state_point_.vel_(1), state_point_.vel_(2));
  fprintf(log_file, "%lf %lf %lf ", 0.0, 0.0, 0.0);
  fprintf(log_file, "%lf %lf %lf ", state_point_.bg_(0), state_point_.bg_(1), state_point_.bg_(2));
  fprintf(log_file, "%lf %lf %lf ", state_point_.ba_(0), state_point_.ba_(1), state_point_.ba_(2));
  fprintf(log_file, "%lf %lf %lf ", state_point_.grav_[0], state_point_.grav_[1], state_point_.grav_[2]);
  fprintf(log_file, "\r\n");
  fflush(log_file);
}

void LidarInertialOdometry::matchAndFill(StateIkfom &s, esekfom::DynShareDataStruct<double> &ekfom_data)
{
  double match_start = omp_get_wtime();
  laser_cloud_ori_->clear();
  corr_normvect_->clear();
  total_residual_ = 0.0;

#ifdef MP_EN
  omp_set_num_threads(MP_PROC_NUM);
#pragma omp parallel for
#endif
  for (int i = 0; i < feats_down_size_; i++)
  {
    PointType &point_body = feats_down_body_->points[i];
    PointType &point_world = feats_down_world_->points[i];

    V3D p_body(point_body.x, point_body.y, point_body.z);
    V3D p_global(s.rot_ * (s.offset_r_l_i_ * p_body + s.offset_t_l_i_) + s.pos_);
    point_world.x = p_global(0);
    point_world.y = p_global(1);
    point_world.z = p_global(2);
    point_world.intensity = point_body.intensity;

    std::vector<float> point_search_sq_dis(NUM_MATCH_POINTS);
    auto &points_near = nearest_points_[i];

    if (ekfom_data.converge_)
    {
      ikdtree_.nearestSearch(point_world, NUM_MATCH_POINTS, points_near, point_search_sq_dis);
      point_selected_surf_[i] = points_near.size() < NUM_MATCH_POINTS ? false : point_search_sq_dis[NUM_MATCH_POINTS - 1] > 5 ? false : true;
    }

    if (!point_selected_surf_[i]) continue;

    VF(4) pabcd;
    point_selected_surf_[i] = false;
    if (esti_plane(pabcd, points_near, 0.1f))
    {
      float pd2 = pabcd(0) * point_world.x + pabcd(1) * point_world.y + pabcd(2) * point_world.z + pabcd(3);
      float score = 1 - 0.9 * fabs(pd2) / sqrt(p_body.norm());
      if (score > 0.9)
      {
        point_selected_surf_[i] = true;
        normvec_->points[i].x = pabcd(0);
        normvec_->points[i].y = pabcd(1);
        normvec_->points[i].z = pabcd(2);
        normvec_->points[i].intensity = pd2;
        res_last_[i] = abs(pd2);
      }
    }
  }

  effct_feat_num_ = 0;
  for (int i = 0; i < feats_down_size_; i++)
  {
    if (point_selected_surf_[i])
    {
      laser_cloud_ori_->points[effct_feat_num_] = feats_down_body_->points[i];
      corr_normvect_->points[effct_feat_num_] = normvec_->points[i];
      total_residual_ += res_last_[i];
      effct_feat_num_++;
    }
  }

  if (effct_feat_num_ < 1)
  {
    ekfom_data.valid_ = false;
    std::cerr << "No Effective Points!" << std::endl;
    return;
  }

  res_mean_last_ = total_residual_ / effct_feat_num_;
  match_time_ += omp_get_wtime() - match_start;
  double solve_start = omp_get_wtime();

  ekfom_data.h_x_ = Eigen::MatrixXd::Zero(effct_feat_num_, 12);
  ekfom_data.h_.resize(effct_feat_num_);

  for (int i = 0; i < effct_feat_num_; i++)
  {
    const PointType &laser_p = laser_cloud_ori_->points[i];
    V3D point_this_be(laser_p.x, laser_p.y, laser_p.z);
    M3D point_be_crossmat;
    point_be_crossmat << SKEW_SYM_MATRX(point_this_be);
    V3D point_this = s.offset_r_l_i_ * point_this_be + s.offset_t_l_i_;
    M3D point_crossmat;
    point_crossmat << SKEW_SYM_MATRX(point_this);

    const PointType &norm_p = corr_normvect_->points[i];
    V3D norm_vec(norm_p.x, norm_p.y, norm_p.z);
    V3D c_vec(s.rot_.conjugate() * norm_vec);
    V3D a_vec(point_crossmat * c_vec);
    if (extrinsic_estimation_enable_)
    {
      V3D b_vec(point_be_crossmat * s.offset_r_l_i_.conjugate() * c_vec);
      ekfom_data.h_x_.block<1, 12>(i, 0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(a_vec), VEC_FROM_ARRAY(b_vec), VEC_FROM_ARRAY(c_vec);
    }
    else
    {
      ekfom_data.h_x_.block<1, 12>(i, 0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(a_vec), 0.0, 0.0, 0.0, 0.0, 0.0, 0.0;
    }
    ekfom_data.h_(i) = -norm_p.intensity;
  }
  solve_time_ += omp_get_wtime() - solve_start;
}

LidarInertialOdometry::ScanStatus LidarInertialOdometry::processOnce()
{
  if (!syncPackages(measures_)) return ScanStatus::Waiting;

  if (flg_first_scan_)
  {
    first_lidar_time_ = measures_.lidar_beg_time_;
    p_imu_->first_lidar_time_ = first_lidar_time_;
    flg_first_scan_ = false;
    return ScanStatus::Skip;
  }

  match_time_ = 0;
  kdtree_search_time_ = 0.0;
  solve_time_ = 0;
  double t0 = omp_get_wtime();

  p_imu_->process(measures_, kf_, feats_undistort_);
  state_point_ = kf_.getX();
  pos_lid_ = state_point_.pos_ + state_point_.rot_ * state_point_.offset_t_l_i_;

  if (feats_undistort_->empty() || (feats_undistort_ == nullptr))
  {
    std::cerr << "No point, skip this scan!" << std::endl;
    return ScanStatus::Skip;
  }

  flg_ekf_inited_ = (measures_.lidar_beg_time_ - first_lidar_time_) >= kInitTime;
  lasermapFovSegment();

  down_size_filter_surf_.setInputCloud(feats_undistort_);
  down_size_filter_surf_.filter(*feats_down_body_);
  double t1 = omp_get_wtime();
  feats_down_size_ = feats_down_body_->points.size();
  if (ikdtree_.root_node == nullptr)
  {
    std::cout << "Initialize the map kdtree" << std::endl;
    if (feats_down_size_ > 5)
    {
      ikdtree_.setDownsampleParam(filter_size_map_min_);
      feats_down_world_->resize(feats_down_size_);
      for (int i = 0; i < feats_down_size_; i++)
      {
        pointBodyToWorld(&(feats_down_body_->points[i]), &(feats_down_world_->points[i]));
      }
      ikdtree_.build(feats_down_world_->points);
    }
    return ScanStatus::Skip;
  }

  kdtree_size_st_ = ikdtree_.size();
  if (feats_down_size_ < 5)
  {
    std::cerr << "No point, skip this scan!" << std::endl;
    return ScanStatus::Skip;
  }

  normvec_->resize(feats_down_size_);
  feats_down_world_->resize(feats_down_size_);

  V3D ext_euler = so3ToEuler(state_point_.offset_r_l_i_);
  fout_pre_ << std::setw(20) << measures_.lidar_beg_time_ - first_lidar_time_ << " " << euler_cur_.transpose() << " "
            << state_point_.pos_.transpose() << " " << ext_euler.transpose() << " " << state_point_.offset_t_l_i_.transpose()
            << " " << state_point_.vel_.transpose() << " " << state_point_.bg_.transpose() << " " << state_point_.ba_.transpose()
            << " " << state_point_.grav_ << std::endl;

  point_search_ind_surf_.resize(feats_down_size_);
  nearest_points_.resize(feats_down_size_);

  double t_update_start = omp_get_wtime();
  double solve_h_time = 0;
  kf_.updateIteratedDynShareModified(kLaserPointCov, solve_h_time);
  state_point_ = kf_.getX();
  euler_cur_ = so3ToEuler(state_point_.rot_);
  pos_lid_ = state_point_.pos_ + state_point_.rot_ * state_point_.offset_t_l_i_;
  orientation_ = Eigen::Quaterniond(state_point_.rot_.coeffs()[3], state_point_.rot_.coeffs()[0],
                                    state_point_.rot_.coeffs()[1], state_point_.rot_.coeffs()[2]);
  double t_update_end = omp_get_wtime();

  double t3 = omp_get_wtime();
  mapIncremental();
  double t5 = omp_get_wtime();

  if (runtime_pos_log_)
  {
    frame_num_++;
    kdtree_size_end_ = ikdtree_.size();
    aver_time_consu_ = aver_time_consu_ * (frame_num_ - 1) / frame_num_ + (t5 - t0) / frame_num_;
    aver_time_icp_ = aver_time_icp_ * (frame_num_ - 1) / frame_num_ + (t_update_end - t_update_start) / frame_num_;
    aver_time_match_ = aver_time_match_ * (frame_num_ - 1) / frame_num_ + (match_time_) / frame_num_;
    aver_time_incre_ = aver_time_incre_ * (frame_num_ - 1) / frame_num_ + (kdtree_incremental_time_) / frame_num_;
    aver_time_solve_ = aver_time_solve_ * (frame_num_ - 1) / frame_num_ + (solve_time_ + solve_h_time) / frame_num_;
    aver_time_const_h_time_ = aver_time_const_h_time_ * (frame_num_ - 1) / frame_num_ + solve_time_ / frame_num_;
    t1_[time_log_counter_] = measures_.lidar_beg_time_;
    s_plot_[time_log_counter_] = t5 - t0;
    s_plot2_[time_log_counter_] = feats_undistort_->points.size();
    s_plot3_[time_log_counter_] = kdtree_incremental_time_;
    s_plot4_[time_log_counter_] = kdtree_search_time_;
    s_plot5_[time_log_counter_] = kdtree_delete_counter_;
    s_plot6_[time_log_counter_] = kdtree_delete_time_;
    s_plot7_[time_log_counter_] = kdtree_size_st_;
    s_plot8_[time_log_counter_] = kdtree_size_end_;
    s_plot9_[time_log_counter_] = aver_time_consu_;
    s_plot10_[time_log_counter_] = add_point_size_;
    time_log_counter_++;
    printf("[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f construct H: %0.6f \n",
           t1 - t0, aver_time_match_, aver_time_solve_, t3 - t1, t5 - t3, aver_time_consu_, aver_time_icp_, aver_time_const_h_time_);
    ext_euler = so3ToEuler(state_point_.offset_r_l_i_);
    fout_out_ << std::setw(20) << measures_.lidar_beg_time_ - first_lidar_time_ << " " << euler_cur_.transpose() << " "
              << state_point_.pos_.transpose() << " " << ext_euler.transpose() << " " << state_point_.offset_t_l_i_.transpose()
              << " " << state_point_.vel_.transpose() << " " << state_point_.bg_.transpose() << " " << state_point_.ba_.transpose()
              << " " << state_point_.grav_ << " " << feats_undistort_->points.size() << std::endl;
    dumpLioStateToLog(fp_);
  }
  return ScanStatus::Updated;
}

PointCloudXYZI::Ptr LidarInertialOdometry::worldCloud() const
{
  PointCloudXYZI::Ptr source(dense_publish_enable_ ? feats_undistort_ : feats_down_body_);
  int size = source->points.size();
  PointCloudXYZI::Ptr world(new PointCloudXYZI(size, 1));
  for (int i = 0; i < size; i++) rgbPointBodyToWorld(&source->points[i], &world->points[i]);
  return world;
}

PointCloudXYZI::Ptr LidarInertialOdometry::bodyCloud() const
{
  int size = feats_undistort_->points.size();
  PointCloudXYZI::Ptr body(new PointCloudXYZI(size, 1));
  for (int i = 0; i < size; i++) rgbPointBodyLidarToImu(&feats_undistort_->points[i], &body->points[i]);
  return body;
}

PointCloudXYZI::Ptr LidarInertialOdometry::effectCloud() const
{
  PointCloudXYZI::Ptr world(new PointCloudXYZI(effct_feat_num_, 1));
  for (int i = 0; i < effct_feat_num_; i++) rgbPointBodyToWorld(&laser_cloud_ori_->points[i], &world->points[i]);
  return world;
}

PointCloudXYZI::Ptr LidarInertialOdometry::accumulateMapCloud()
{
  *pcl_wait_pub_ += *worldCloud();
  return pcl_wait_pub_;
}

void LidarInertialOdometry::saveMap() const
{
  pcl::PCDWriter pcd_writer;
  pcd_writer.writeBinary(map_file_path_, *pcl_wait_pub_);
}

void LidarInertialOdometry::saveScansOnExit() const
{
  if (pcl_wait_save_->size() > 0 && pcd_save_enable_)
  {
    std::string file_name = "scans.pcd";
    std::string all_points_dir(std::string(ROOT_DIR) + "pcd/" + file_name);
    pcl::PCDWriter pcd_writer;
    std::cout << "current scan saved to /pcd/" << file_name << std::endl;
    pcd_writer.writeBinary(all_points_dir, *pcl_wait_save_);
  }
}

void LidarInertialOdometry::writeTimeLog() const
{
  if (!runtime_pos_log_) return;
  FILE *time_log = fopen((root_dir_ + "/runtime_log/fast_lio_time_log.csv").c_str(), "w");
  fprintf(time_log, "time_stamp, total time, scan point size, incremental time, search time, delete size, delete time, tree size st, tree size end, add point size, preprocess time\n");
  for (int i = 0; i < time_log_counter_; i++)
  {
    fprintf(time_log, "%0.8f,%0.8f,%d,%0.8f,%0.8f,%d,%0.8f,%d,%d,%d,%0.8f\n",
            t1_[i], s_plot_[i], int(s_plot2_[i]), s_plot3_[i], s_plot4_[i], int(s_plot5_[i]),
            s_plot6_[i], int(s_plot7_[i]), int(s_plot8_[i]), int(s_plot10_[i]), s_plot11_[i]);
  }
  fclose(time_log);
}
