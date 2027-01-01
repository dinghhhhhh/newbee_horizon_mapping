#include <iostream>

#include "engine/voxel_slam_engine.hpp"
#include "io/map_archive.hpp"
#include "io/session_directory.hpp"
#include "io/visual_publisher.hpp"
#include "mapping/motion_initializer.hpp"

using namespace std;

/** @brief 按配置初始化 EKF/外参、运行参数与滑动窗口缓冲 */
VoxelSlamEngine::VoxelSlamEngine(const VoxelSlamConfig & config)
: config_(config),
  visual_(std::make_unique<VisualPublisher>()),
  archive_(std::make_unique<MapArchive>()),
  initializer_(std::make_unique<MotionInitializer>())
{
  double cov_gyr_, cov_acc_, rand_walk_gyr, rand_walk_acc;
  vector<double> vecR(9), vecT(3);
  scan_poses_ = new ScanPoseList();
  keyframes_ = new KeyframeList();

  bagname_ = config.bagname;
  savepath_ = normalizeSavePath(config.savepath);
  vecT = config.extrinsic_tran;
  vecR = config.extrinsic_rota;
  is_save_map_ = config.is_save_map;
  is_finish_.store(config.finish);
  odom_ekf_.imu_topic_ = config.imu_topic;

  cov_gyr_ = config.odom_cov_gyr;
  cov_acc_ = config.odom_cov_acc;
  rand_walk_gyr = config.odom_rdw_gyr;
  rand_walk_acc = config.odom_rdw_acc;
  down_size_ = config.down_size;
  params_.lidar_noise.dept_err = config.dept_err;
  params_.lidar_noise.beam_err = config.beam_err;
  params_.voxel_map.voxel_size = config.voxel_size;
  params_.voxel_map.min_eigen_value = config.min_eigen_value;
  degrade_bound_ = config.degrade_bound;
  point_notime_ = config.point_notime;
  sensors_.point_notime_ = point_notime_;
  odom_ekf_.point_notime_ = point_notime_;

  odom_ekf_.cov_gyr_ << cov_gyr_, cov_gyr_, cov_gyr_;
  odom_ekf_.cov_acc_ << cov_acc_, cov_acc_, cov_acc_;
  odom_ekf_.cov_bias_gyr_ << rand_walk_gyr, rand_walk_gyr, rand_walk_gyr;
  odom_ekf_.cov_bias_acc_ << rand_walk_acc, rand_walk_acc, rand_walk_acc;
  odom_ekf_.lid_offset_to_imu_ << vecT[0], vecT[1], vecT[2];
  odom_ekf_.lid_rot_to_imu_ << vecR[0], vecR[1], vecR[2], vecR[3], vecR[4], vecR[5], vecR[6],
    vecR[7], vecR[8];
  extrin_para_.R = odom_ekf_.lid_rot_to_imu_;
  extrin_para_.p = odom_ekf_.lid_offset_to_imu_;
  params_.voxel_map.min_point << 5, 5, 5, 5;

  win_size_ = config.win_size;
  params_.voxel_map.max_layer = config.max_layer;
  params_.gba.max_layer = config.max_layer;
  cov_gyr_ = config.lba_cov_gyr;
  cov_acc_ = config.lba_cov_acc;
  rand_walk_gyr = config.lba_rdw_gyr;
  rand_walk_acc = config.lba_rdw_acc;
  params_.voxel_map.min_ba_point = config.min_ba_point;
  params_.voxel_map.plane_eigen_value_thre = config.plane_eigen_value_thre;
  params_.imu_coef = config.imu_coef;
  thread_num_ = config.thread_num;

  // yaml 中的平面阈值取倒数，便于后续用特征值比判断。
  for (double & iter : params_.voxel_map.plane_eigen_value_thre)
  {
    iter = 1.0 / iter;
  }

  params_.imu_pre.noise_meas.setZero();
  params_.imu_pre.noise_walk.setZero();
  params_.imu_pre.noise_meas.diagonal() << cov_gyr_, cov_gyr_, cov_gyr_, cov_acc_, cov_acc_,
    cov_acc_;
  params_.imu_pre.noise_walk.diagonal() << rand_walk_gyr, rand_walk_gyr, rand_walk_gyr,
    rand_walk_acc, rand_walk_acc, rand_walk_acc;
  params_.mp.resize(win_size_);

  const SessionDirectoryStatus dir_status = prepareSessionDirectory(savepath_, bagname_);
  if (dir_status != SessionDirectoryStatus::Created && is_save_map_ == 1)
  {
    if (dir_status == SessionDirectoryStatus::AlreadyExists)
    {
      printf("The pointcloud will be saved in this run.\n");
      printf("So please clear or rename the existed folder.\n");
    }
    else
    {
      printf("save_path is empty or the session directory cannot be created.\n");
    }
    printf("Disable is_save_map for this run to keep the component alive.\n");
    is_save_map_ = 0;
  }

  sws_.resize(thread_num_);
  pl_tree_.reset(new pcl::PointCloud<PointType>());
  cout << "bagname_: " << bagname_ << endl;
}

VoxelSlamEngine::~VoxelSlamEngine()
{
  if (!sws_.empty())
  {
    for (auto & kv : surf_map_)
    {
      if (kv.second)
      {
        kv.second->clearSlwd(sws_[0]);
      }
    }
    for (auto & kv : map_loop_)
    {
      if (kv.second)
      {
        kv.second->clearSlwd(sws_[0]);
      }
    }
  }
  surf_map_.clear();
  surf_map_slide_.clear();
  map_loop_.clear();
  octos_release_.clear();

  for (auto & pool : sws_)
  {
    for (SlideWindow * sw : pool)
    {
      delete sw;
    }
    pool.clear();
  }

  for (auto * session : multimap_scan_poses_)
  {
    delete session;
  }
  multimap_scan_poses_.clear();
  scan_poses_ = nullptr;

  for (auto * session : multimap_keyframes_)
  {
    delete session;
  }
  multimap_keyframes_.clear();
  keyframes_ = nullptr;

  buf_lba2loop_.clear();
  buf_lba2loop_tem_.clear();
}

void VoxelSlamEngine::pushImu(const ImuSamplePtr & sample)
{
  sensors_.pushImu(sample);
}

void VoxelSlamEngine::pushLidar(const pcl::PointCloud<PointType>::Ptr & pl_ptr, double t0)
{
  sensors_.pushLidar(pl_ptr, t0);
}

void VoxelSlamEngine::requestFinish(bool finish)
{
  is_finish_.store(finish);
}

void VoxelSlamEngine::start()
{
  running_.store(true);
  // 三条算法线程直接跑引擎成员函数，状态仍由 VoxelSlamEngine 持有。
  thread_loop_ = std::thread(&VoxelSlamEngine::thdLoopClosure, this);
  thread_gba_ = std::thread(&VoxelSlamEngine::thdGlobalmapping, this);
  thread_odom_ = std::thread(&VoxelSlamEngine::thdOdometryLocalmapping, this);
}

void VoxelSlamEngine::stop()
{
  // 停线程与 finish 最终优化分开：卸载时只要求退出，避免 GBA 握手把 join 卡死。
  running_.store(false);
  gba_handshake_.abort();
  if (thread_odom_.joinable())
  {
    thread_odom_.join();
  }
  if (thread_loop_.joinable())
  {
    thread_loop_.join();
  }
  if (thread_gba_.joinable())
  {
    thread_gba_.join();
  }
}
