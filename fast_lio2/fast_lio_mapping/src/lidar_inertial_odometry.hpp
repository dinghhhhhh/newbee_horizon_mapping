#ifndef FAST_LIO_LIDAR_INERTIAL_ODOMETRY_HPP
#define FAST_LIO_LIDAR_INERTIAL_ODOMETRY_HPP

// 算法层。不创建订阅、发布、TF 和服务。
// 节点把点云和 IMU 送进来，processOnce 做同步、去畸变、匹配和地图更新。
// 滤波库的测量回调必须是普通函数指针，shareModel 是这个静态入口。

#include <condition_variable>
#include <deque>
#include <fstream>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <pcl/filters/voxel_grid.h>

#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include <ikd_tree/ikd_tree.h>

#include "imu_process.hpp"
#include <livox_preprocess/livox_preprocessor.h>

class LidarInertialOdometry
{
public:
  enum class ScanStatus
  {
    Waiting,
    Skip,
    Updated
  };

  struct Options
  {
    int num_max_iterations = 4;
    std::string map_file_path;
    bool time_sync_enable = false;
    double time_diff_lidar_to_imu = 0.0;
    double filter_size_corner = 0.5;
    double filter_size_surf = 0.5;
    double filter_size_map = 0.5;
    double cube_len = 200.0;
    float det_range = 300.f;
    double fov_deg = 180.0;
    double gyr_cov = 0.1;
    double acc_cov = 0.1;
    double b_gyr_cov = 0.0001;
    double b_acc_cov = 0.0001;
    double blind = 0.5;
    int scan_line = 4;
    int point_filter_num = 3;
    bool feature_extract_enable = false;
    bool runtime_pos_log = false;
    bool extrinsic_estimation_enable = true;
    bool pcd_save_enable = false;
    bool dense_publish_enable = true;
    std::vector<double> extrin_t;
    std::vector<double> extrin_r;
  };

  explicit LidarInertialOdometry(const Options &options);
  ~LidarInertialOdometry();

  LidarInertialOdometry(const LidarInertialOdometry &) = delete;
  LidarInertialOdometry &operator=(const LidarInertialOdometry &) = delete;

  void pushLidar(const sensor_msgs::msg::PointCloud2::UniquePtr &msg);
  void pushImu(const sensor_msgs::msg::Imu::UniquePtr &msg);
  ScanStatus processOnce();

  const StateIkfom &state() const { return state_point_; }
  Eigen::Quaterniond orientation() const { return orientation_; }
  double lidarEndTime() const { return lidar_end_time_; }
  esekfom::Esekf<StateIkfom, 12, InputIkfom>::cov covariance() const { return kf_.getP(); }

  PointCloudXYZI::Ptr worldCloud() const;
  PointCloudXYZI::Ptr bodyCloud() const;
  PointCloudXYZI::Ptr effectCloud() const;
  PointCloudXYZI::Ptr accumulateMapCloud();
  void saveMap() const;
  void saveScansOnExit() const;
  void writeTimeLog() const;

private:
  static void shareModel(StateIkfom &s, esekfom::DynShareDataStruct<double> &ekfom_data);
  void matchAndFill(StateIkfom &s, esekfom::DynShareDataStruct<double> &ekfom_data);

  void pointBodyToWorld(PointType const * const pi, PointType * const po) const;
  template<typename T>
  void pointBodyToWorld(const Eigen::Matrix<T, 3, 1> &pi, Eigen::Matrix<T, 3, 1> &po) const;
  void rgbPointBodyToWorld(PointType const * const pi, PointType * const po) const;
  void rgbPointBodyLidarToImu(PointType const * const pi, PointType * const po) const;
  void pointsCacheCollect();
  void lasermapFovSegment();
  bool syncPackages(MeasureGroup &meas);
  void mapIncremental();
  void dumpLioStateToLog(FILE *log_file) const;

  static LidarInertialOdometry *active_;

  static constexpr double kInitTime = 0.1;
  static constexpr double kLaserPointCov = 0.001;
  static constexpr int kMaxLog = 720000;
  static constexpr float kMoveThreshold = 1.5f;

  Options options_;
  bool runtime_pos_log_ = false;
  bool extrinsic_estimation_enable_ = true;
  bool pcd_save_enable_ = false;
  bool dense_publish_enable_ = true;
  bool time_sync_enable_ = false;

  double kdtree_incremental_time_ = 0.0;
  double kdtree_search_time_ = 0.0;
  double kdtree_delete_time_ = 0.0;
  double t1_[kMaxLog]{};
  double s_plot_[kMaxLog]{};
  double s_plot2_[kMaxLog]{};
  double s_plot3_[kMaxLog]{};
  double s_plot4_[kMaxLog]{};
  double s_plot5_[kMaxLog]{};
  double s_plot6_[kMaxLog]{};
  double s_plot7_[kMaxLog]{};
  double s_plot8_[kMaxLog]{};
  double s_plot9_[kMaxLog]{};
  double s_plot10_[kMaxLog]{};
  double s_plot11_[kMaxLog]{};
  double match_time_ = 0;
  double solve_time_ = 0;
  int kdtree_size_st_ = 0;
  int kdtree_size_end_ = 0;
  int add_point_size_ = 0;
  int kdtree_delete_counter_ = 0;

  float res_last_[100000]{};
  float det_range_ = 300.0f;
  double time_diff_lidar_to_imu_ = 0.0;

  std::mutex mtx_buffer_;
  std::condition_variable sig_buffer_;

  std::string root_dir_ = ROOT_DIR;
  std::string map_file_path_;

  double res_mean_last_ = 0.05;
  double total_residual_ = 0.0;
  double last_timestamp_lidar_ = 0;
  double last_timestamp_imu_ = -1.0;
  double filter_size_corner_min_ = 0;
  double filter_size_surf_min_ = 0;
  double filter_size_map_min_ = 0;
  double cube_len_ = 0;
  double half_fov_cos_ = 0;
  double fov_deg_full_ = 0;
  double lidar_end_time_ = 0;
  double first_lidar_time_ = 0.0;
  int effct_feat_num_ = 0;
  int time_log_counter_ = 0;
  int scan_count_ = 0;
  int publish_count_ = 0;
  int feats_down_size_ = 0;
  int frame_num_ = 0;
  bool point_selected_surf_[100000]{};
  bool lidar_pushed_ = false;
  bool flg_first_scan_ = true;
  bool flg_ekf_inited_ = false;
  bool is_first_lidar_ = true;
  bool localmap_initialized_ = false;
  bool timediff_set_flg_ = false;
  double timediff_lidar_wrt_imu_ = 0.0;
  double lidar_mean_scantime_ = 0.0;
  int scan_num_ = 0;
  double aver_time_consu_ = 0;
  double aver_time_icp_ = 0;
  double aver_time_match_ = 0;
  double aver_time_incre_ = 0;
  double aver_time_solve_ = 0;
  double aver_time_const_h_time_ = 0;

  std::vector<std::vector<int>> point_search_ind_surf_;
  std::vector<ikd::BoxPointType> cub_needrm_;
  std::vector<PointVector> nearest_points_;
  std::deque<double> time_buffer_;
  std::deque<PointCloudXYZI::Ptr> lidar_buffer_;
  std::deque<sensor_msgs::msg::Imu::ConstSharedPtr> imu_buffer_;

  PointCloudXYZI::Ptr feats_from_map_;
  PointCloudXYZI::Ptr feats_undistort_;
  PointCloudXYZI::Ptr feats_down_body_;
  PointCloudXYZI::Ptr feats_down_world_;
  PointCloudXYZI::Ptr normvec_;
  PointCloudXYZI::Ptr laser_cloud_ori_;
  PointCloudXYZI::Ptr corr_normvect_;
  PointCloudXYZI::Ptr feats_array_;
  PointCloudXYZI::Ptr pcl_wait_pub_;
  PointCloudXYZI::Ptr pcl_wait_save_;

  pcl::VoxelGrid<PointType> down_size_filter_surf_;
  pcl::VoxelGrid<PointType> down_size_filter_map_;
  ikd::KdTree<PointType> ikdtree_;
  ikd::BoxPointType local_map_points_;

  V3F x_axis_point_body_;
  V3F x_axis_point_world_;
  V3D euler_cur_;
  V3D lidar_t_wrt_imu_;
  M3D lidar_r_wrt_imu_;
  Eigen::Quaterniond orientation_;

  MeasureGroup measures_;
  esekfom::Esekf<StateIkfom, 12, InputIkfom> kf_;
  StateIkfom state_point_;
  vect3 pos_lid_;

  std::shared_ptr<LivoxPreprocessor> pointcloud_process_;
  std::shared_ptr<ImuProcess> p_imu_;

  double epsi_[23] = {0.001};
  FILE *fp_ = nullptr;
  std::ofstream fout_pre_;
  std::ofstream fout_out_;
  std::ofstream fout_dbg_;
};

template<typename T>
void LidarInertialOdometry::pointBodyToWorld(const Eigen::Matrix<T, 3, 1> &pi, Eigen::Matrix<T, 3, 1> &po) const
{
  V3D p_body(pi[0], pi[1], pi[2]);
  V3D p_global(state_point_.rot_ * (state_point_.offset_r_l_i_ * p_body + state_point_.offset_t_l_i_) + state_point_.pos_);
  po[0] = p_global(0);
  po[1] = p_global(1);
  po[2] = p_global(2);
}

#endif
