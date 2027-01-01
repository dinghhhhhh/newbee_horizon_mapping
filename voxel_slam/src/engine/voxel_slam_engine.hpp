/**
 * @file voxel_slam_engine.hpp
 * @brief Voxel-SLAM 算法核心 VoxelSlamEngine：LIO 里程计、局部建图、回环与全局 BA
 *
 * 处理流程：同步点云/IMU → 初始化对齐 → 滑动窗口 LIO/LBA →
 * 回环检测与位姿图优化 → HBA 全局建图 → 可选落盘存图
 */

#ifndef ENGINE_VOXEL_SLAM_ENGINE_HPP
#define ENGINE_VOXEL_SLAM_ENGINE_HPP

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include <Eigen/Eigenvalues>
#include <Eigen/Sparse>
#include <Eigen/SparseQR>
#include <gtsam/inference/Symbol.h>
#include <gtsam/navigation/CombinedImuFactor.h>
#include <gtsam/navigation/ImuFactor.h>
#include <gtsam/nonlinear/GaussNewtonOptimizer.h>
#include <gtsam/nonlinear/ISAM2.h>
#include <gtsam/nonlinear/LevenbergMarquardtOptimizer.h>
#include <gtsam/nonlinear/Values.h>
#include <malloc.h>
#include <pcl/kdtree/kdtree_flann.h>

#include "loop/std_descriptor.hpp"
#include "loop/std_manager.hpp"
#include "odometry/ekf_imu.hpp"
#include "engine/gba_handshake.hpp"
#include "common/imu_sample.hpp"
#include "global/octree_gba.hpp"
#include "loop/plane_icp.hpp"
#include "loop/pose_graph.hpp"
#include "loop/scan_pose.hpp"
#include "mapping/ba_optimizer.hpp"
#include "odometry/lidar_factor.hpp"
#include "mapping/octree.hpp"
#include "odometry/point_with_variance.hpp"
#include "mapping/voxel_operations.hpp"
#include "odometry/point_variance.hpp"
#include "odometry/sensor_sync.hpp"
#include "common/slam_params.hpp"
#include "common/slam_runtime.hpp"
#include "common/imu_state.hpp"
#include "common/point_cluster.hpp"
#include "common/point_types.hpp"
#include "common/so3.hpp"
#include "common/voxel_downsample.hpp"
#include "common/voxel_index.hpp"

/** @brief 由 VoxelSlamNode 填入的算法参数，算法侧不再读取 ROS 参数 */
struct VoxelSlamConfig
{
  std::string lid_topic = "/livox/lidar";
  std::string imu_topic = "/livox/imu";
  std::string bagname = "site3_handheld_4";
  std::string savepath;
  std::string previous_map;
  double blind = 0.1;
  int point_filter_num = 3;
  std::vector<double> extrinsic_tran{0, 0, 0};
  std::vector<double> extrinsic_rota{1, 0, 0, 0, 1, 0, 0, 0, 1};
  int is_save_map = 0;
  bool finish = false;

  double odom_cov_gyr = 0.1;
  double odom_cov_acc = 0.1;
  double odom_rdw_gyr = 1e-4;
  double odom_rdw_acc = 1e-4;
  double down_size = 0.1;
  double dept_err = 0.02;
  double beam_err = 0.05;
  double voxel_size = 1;
  double min_eigen_value = 0.0025;
  int degrade_bound = 10;
  int point_notime = 0;

  int win_size = 10;
  int max_layer = 2;
  double lba_cov_gyr = 0.1;
  double lba_cov_acc = 0.1;
  double lba_rdw_gyr = 1e-4;
  double lba_rdw_acc = 1e-4;
  int min_ba_point = 20;
  std::vector<double> plane_eigen_value_thre{1, 1, 1, 1};
  double imu_coef = 1e-4;
  int thread_num = 5;

  double jud_default = 0.45;
  double icp_eigval = 14;
  double ratio_drift = 0.05;
  int curr_halt = 10;
  int prev_halt = 30;
  int loop_acsize = 10;
  int loop_mgsize = 5;

  double gba_voxel_size = 1.0;
  double gba_min_eigen_value = 0.01;
  std::vector<double> gba_eigen_value_array{1, 1, 1, 1};
  int gba_total_max_iter = 1;
};

/**
 * @class VoxelSlamEngine
 * @brief Voxel-SLAM 算法核心
 *
 * 负责多线程里程计与局部建图、回环闭环、分层全局 BA（HBA），
 * 维护体素地图/关键帧。ROS 订阅发布由 VoxelSlamNode 负责。
 */
class VoxelSlamEngine
{
public:
  pcl::PointCloud<PointType> pcl_path_;  // 轨迹点云（可视化）
  ImuState x_curr_, extrin_para_;        // 当前 IMU 状态；雷达相对 IMU 外参
  ImuEkf odom_ekf_;                      // IMU-EKF 里程计估计器
  OctoTreeMap surf_map_;                 // 全局体素表面地图，拥有 OctoTree
  OctoTreeView surf_map_slide_;          // 本轮活跃体素观察表
  double down_size_;                     // 里程计降采样体素边长（米）

  int win_size_;                                                // 局部 BA 滑动窗口帧数
  std::vector<ImuState> x_buf_;                                 // 窗口内位姿缓冲
  std::vector<PVecPtr> pvec_buf_;                               // 窗口内带协方差点云缓冲
  std::deque<std::unique_ptr<ImuPreintegration>> imu_pre_buf_;  // 窗口内 IMU 预积分因子
  int win_count_ = 0, win_base_ = 0;             // 当前窗口有效帧数；窗口起始序号
  std::vector<std::vector<SlideWindow *>> sws_;  // 各线程滑动窗口体素缓存池

  ScanPoseList * scan_poses_;  // 扫描位姿序列（回环/多地图）
  std::mutex mtx_loop_;        // 保护回环相关队列与关键帧写入
  std::deque<ScanPosePtr> buf_lba2loop_, buf_lba2loop_tem_;  // LBA→回环 待处理扫描队列及临时缓冲
  KeyframeList * keyframes_;                                 // 关键帧列表
  std::atomic<int> loop_detect_{0};                           // 回环检测触发计数/标志
  OctoTreeMap map_loop_;                                     // 回环用局部体素地图
  ImuState dx_;                                              // 回环修正增量位姿
  pcl::PointCloud<PointType>::Ptr pl_kdmap_;                 // 关键帧位置点云（KD 检索）
  pcl::KdTreeFLANN<PointType> kd_keyframes_;                 // 关键帧空间索引
  int history_kfsize_ = 0;                                   // 历史关键帧数量快照
  std::vector<OctoTree *> octos_release_;                    // 待延迟释放的八叉树节点
  std::atomic<int> reset_flag_{0};                            // 系统复位请求标志
  std::atomic<int> g_update_{0};                              // 重力/状态更新标志
  int thread_num_ = 5;                                       // 体素并行处理线程数
  int degrade_bound_ = 10;                                   // 退化判定连续失败上限

  std::vector<ScanPoseList *> multimap_scan_poses_;  // 多会话扫描位姿
  std::vector<KeyframeList *> multimap_keyframes_;   // 多会话关键帧
  GbaHandshake gba_handshake_;                       // 回环与全局建图的 GBA 握手
  int gba_size_ = 0;                                 // 参与 GBA 的关键帧规模
  std::vector<int> cnct_map_;                        // 多地图连通关系索引
  std::mutex mtx_keyframe_;                          // 保护关键帧与 GBA 边写入
  PgoEdges gba_edges1_, gba_edges2_;                 // HBA 上下游位姿图边
  std::atomic<bool> is_finish_{false};               // 是否结束建图流程

  std::vector<std::string> session_names_;  // 多会话名称列表
  std::string bagname_, savepath_;          // 本次运行会话名；地图保存根路径
  int is_save_map_;                         // 是否落盘保存点云地图（0/1）
  VoxelSlamConfig config_;                  // 启动时由节点写入的算法参数
  SlamParams params_;                       // 注入到地图 / BA / 预积分的运行参数
  SensorSync sensors_;                      // IMU / 点云同步缓冲
  std::unique_ptr<class VisualPublisher> visual_;
  std::unique_ptr<class MapArchive> archive_;
  std::unique_ptr<class MotionInitializer> initializer_;
  int point_notime_ = 0;
  std::atomic<bool> running_{true};

  /** @brief 按配置初始化 EKF/外参与滑动窗口缓冲 */
  explicit VoxelSlamEngine(const VoxelSlamConfig & config);
  ~VoxelSlamEngine();

  void pushImu(const ImuSamplePtr & sample);
  void pushLidar(const pcl::PointCloud<PointType>::Ptr & pl_ptr, double t0);
  void requestFinish(bool finish);
  void start();
  void stop();

  /**
   * @brief 里程计阶段点到平面 ICP/因子对齐，更新当前位姿
   * @param pptr 当前帧带协方差点云
   * @return 估计成功返回 true（退化等失败返回 false）
   */
  bool lioStateEstimation(PVecPtr pptr);

  pcl::PointCloud<PointType>::Ptr pl_tree_;  // 初始化阶段 KD 树输入点云
  /** @brief 初始化阶段基于 KD 树的点到平面对齐（冷启动） */
  void lioStateEstimationKdtree(PVecPtr pptr);

  /** @brief 回环检测成功后，用相对位姿修正当前地图与窗口状态 */
  void loopUpdate();

  /**
   * @brief 将历史关键帧按行程加载进局部体素地图，供回环匹配
   * @param jour 当前累计行程（米）
   */
  void keyframeLoading(double jour);

  /**
   * @brief 运动初始化：重力对齐、运动补偿与初始窗口建图
   * @return 初始化完成状态码（实现内约定）
   */
  int initialization(std::deque<ImuSamplePtr> & imus,
                     Eigen::MatrixXd & hess,
                     LidarFactor & voxhess,
                     PLV(3) & pwld,
                     pcl::PointCloud<PointType>::Ptr pcl_curr);

  /** @brief 清空窗口/地图等运行态并重置 EKF，准备重新初始化 */
  void systemReset(std::deque<ImuSamplePtr> & imus);

  /**
   * @brief 局部 BA 后多线程边缘化：更新体素地图并剔除最老扫描点
   * @param feat_map 待边缘化的体素地图
   * @param jour 当前行程（米）
   * @param win_count_ 窗口帧数
   * @param xs 窗口位姿
   * @param voxopt 激光因子/优化器
   * @param sw 本线程滑动窗口缓冲
   */
  void multiMargi(OctoTreeView & feat_map,
                  double jour,
                  int win_count_,
                  std::vector<ImuState> & xs,
                  LidarFactor & voxopt,
                  std::vector<SlideWindow *> & sw);

  /** @brief 多线程平面判定与八叉树再切分，重建局部体素结构 */
  void multiRecut(OctoTreeView & feat_map,
                  int win_count_,
                  std::vector<ImuState> & xs,
                  LidarFactor & voxopt,
                  std::vector<std::vector<SlideWindow *>> & sws);

  /** @brief 里程计与局部建图主线程：同步传感器、LIO、LBA、边缘化 */
  void thdOdometryLocalmapping();

  /**
   * @brief 构建回环位姿图（初值、因子边、噪声模型）
   * @param initial GTSAM 初值
   * @param graph 非线性因子图
   * @param cur_id 当前关键帧/节点 ID
   * @param lp_edges 回环边集合
   * @param default_noise 默认边噪声
   * @param ids / stepsizes 节点与分段尺寸
   * @param lpedge_enable 是否启用回环边
   */
  void buildGraph(gtsam::Values & initial,
                  gtsam::NonlinearFactorGraph & graph,
                  int cur_id,
                  PgoEdges & lp_edges,
                  gtsam::noiseModel::Diagonal::shared_ptr default_noise,
                  std::vector<int> & ids,
                  std::vector<int> & stepsizes,
                  int lpedge_enable);

  /** @brief 回环闭环主线程；同时驱动 HBA 的 top-down 过程 */
  void thdLoopClosure();

  /** @brief HBA 自上而下：在位姿图上传播/优化子图约束 */
  void topDownProcess(gtsam::Values & initial,
                      gtsam::NonlinearFactorGraph & graph,
                      std::vector<int> & ids,
                      std::vector<int> & stepsizes);

  /**
   * @brief HBA 自下而上：在关键帧子图间添加相对边
   * @param max_iter 最大迭代次数
   * @param thread_num_ 并行线程数
   * @param plptr 可选输出点云（调试）
   */
  void hbaAddEdge(std::vector<ImuState> & p_xs,
                  std::vector<Keyframe *> & p_smps,
                  PgoEdges & gba_edges,
                  std::vector<int> & maps,
                  int max_iter,
                  int thread_num_,
                  pcl::PointCloud<PointType>::Ptr plptr = nullptr);

  /** @brief 全局建图主线程：触发并执行 HBA/GBA 底向上优化 */
  void thdGlobalmapping();

private:
  std::thread thread_odom_;
  std::thread thread_loop_;
  std::thread thread_gba_;
};

#endif  // ENGINE_VOXEL_SLAM_ENGINE_HPP
