/**
 * @file octree.hpp
 * @brief 滑动窗口体素八叉树：Keyframe、SlideWindow 与 OctoTree
 *
 * 在线建图核心结构：按体素聚合多帧点，平面判定后切分/边缘化，
 * 并向 LidarFactor 输出 BA 用的平面约束。
 */

#ifndef MAPPING_OCTREE_HPP
#define MAPPING_OCTREE_HPP

#include <memory>
#include <mutex>
#include <unordered_map>

#include <Eigen/Eigenvalues>

#include "odometry/lidar_factor.hpp"
#include "odometry/point_with_variance.hpp"
#include "common/slam_params.hpp"

/**
 * @struct Keyframe
 * @brief 关键帧：位姿 + 关联点云，用于回环/全局可视化
 */
// 10 scans merge into a keyframe
struct Keyframe
{
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  ImuState x0;                            // 关键帧位姿
  pcl::PointCloud<PointType>::Ptr plptr;  // 关键帧点云
  int exist;                              // 是否有效
  int id, mp;                             // 帧 ID / 映射索引
  float jour;                             // 里程累计

  Keyframe(ImuState & _x0);

  void generate(pcl::PointCloud<PointType> & pl_send,
                Eigen::Matrix3d rot = Eigen::Matrix3d::Identity(),
                Eigen::Vector3d tra = Eigen::Vector3d(0, 0, 0));
};

/**
 * @class SlideWindow
 * @brief 体素内滑动窗口缓存：各帧局部点与局部 PointCluster
 */
// The sldingwindow in each voxel nodes
class SlideWindow
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  std::vector<PVec> points;               // 各窗口帧的局部点（含协方差）
  std::vector<PointCluster> pcrs_local_;  // 各窗口帧的局部点簇

  SlideWindow(int wdsize_);

  void resize(int wdsize_);

  void clear();
};

/**
 * @class OctoTree
 * @brief 自适应八叉树体素节点
 *
 * 职责：接收窗口帧点 / 固定地图点并维护二阶矩；平面判定；非平面则八叉切分；
 * 边缘化旧帧、更新平面参数与不确定性；向 LidarFactor 提交优化因子。
 */
class OctoTree
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  SlideWindow * sw = nullptr;            // 当前叶节点滑动窗（非叶为空）
  PointCluster pcr_add_;                 // 世界系累计点簇
  Eigen::Matrix<double, 9, 9> cov_add_;  // 点簇不确定性（9 维矩协方差）

  PointCluster pcr_fix_;  // 已边缘化固定点簇
  PVec point_fix_;        // 固定地图点（含 var）

  int layer, octo_state_, wdsize_;  // 层深 / 0=叶 1=已切分 / 窗口长
  OctoTree * leaves[8];             // 八叉子节点
  double voxel_center_[3];          // 体素中心（世界系）
  double jour = 0;                  // 最近更新里程
  float quater_length_;             // 体素半边长的一半（子节点偏移用）

  Plane plane;            // 拟合平面（中心、法向、协方差）
  bool isexist_ = false;  // 本轮是否仍有观测

  Eigen::Vector3d eig_value_;   // PCA 特征值（升序）
  Eigen::Matrix3d eig_vector_;  // PCA 特征向量

  int last_num_ = 0, opt_state_ = -1;  // 上次平面更新点数 / 因子索引
  std::mutex voxel_mutex_;             // 推点互斥锁

  VoxelMapParams * map_params_ = nullptr;  // 指向引擎持有的体素阈值
  int * mp_ = nullptr;                     // 指向窗口槽位映射

  OctoTree(int _l, int _w, VoxelMapParams * map_params, int * mp);
  ~OctoTree();

  /** @brief 向叶节点推入一帧观测点（世界系 pw + 局部 pv） */
  void push(int ord,
            const PointVar & pv,
            const Eigen::Vector3d & pw,
            std::vector<SlideWindow *> & sws);

  /** @brief 推入固定地图点并累计协方差 */
  void pushFix(PointVar & pv);

  /** @brief 推入固定地图点（不累计 9×9 协方差） */
  void pushFixNovar(PointVar & pv);

  /** @brief 根据特征值判定是否为平面；true 表示平面 */
  bool planeJudge(Eigen::Vector3d & eig_values_);

  /** @brief 递归分配：叶则 push，否则落入对应子节点 */
  void allocate(int ord,
                const PointVar & pv,
                const Eigen::Vector3d & pw,
                std::vector<SlideWindow *> & sws);

  /** @brief 固定点递归分配（无协方差路径） */
  void allocateFix(PointVar & pv);

  /** @brief 将固定点按八叉切分下推到子节点 */
  void fixDivide(std::vector<SlideWindow *> & sws);

  /** @brief 将第 si 帧窗口点按位姿变换后下推到子节点 */
  void subdivide(int si, ImuState & xx, std::vector<SlideWindow *> & sws);

  /** @brief 由累计点簇与 PCA 更新平面中心、法向与 plane_var */
  void planeUpdate();

  /** @brief 递归重切分：非平面且未到最大层则八叉分裂 */
  void recut(int win_count_, std::vector<ImuState> & x_buf_, std::vector<SlideWindow *> & sws);

  /** @brief 边缘化前 mgsize 帧：更新固定点簇与平面 */
  void margi(int win_count_,
             int mgsize,
             std::vector<ImuState> & x_buf_,
             const LidarFactor & vox_opt);

  // Extract the LiDAR factor
  /** @brief 将本节点（或子树）平面约束写入 LidarFactor */
  void trasOpt(LidarFactor & vox_opt);

  /** @brief 在子树中匹配世界点到平面，返回最大概率平面 */
  int match(Eigen::Vector3d & wld,
            Plane *& pla,
            double & max_prob,
            Eigen::Matrix3d & var_wld,
            double & sigma_d,
            OctoTree *& oc);

  /** @brief 收集子树指针以便统一释放 */
  void trasPtr(std::vector<OctoTree *> & octos_release_);

  // Extract the point cloud std::map for debug
  /** @brief 可视化：固定点与窗口点分别输出 */
  void trasDisplay(int win_count_,
                   pcl::PointCloud<PointType> & pl_fixd,
                   pcl::PointCloud<PointType> & pl_wind,
                   std::vector<ImuState> & x_buf_);

  /** @brief 判断世界点是否落在本体素 AABB 内 */
  bool inside(Eigen::Vector3d & wld);

  /** @brief 回收本节点 SlideWindow 到池中 */
  void clearSlwd(std::vector<SlideWindow *> & sws);
};

using OctoTreeMap = std::unordered_map<VoxelLoc, std::unique_ptr<OctoTree>>;
using OctoTreeView = std::unordered_map<VoxelLoc, OctoTree *>;
using KeyframePtr = std::unique_ptr<Keyframe>;
using KeyframeList = std::vector<KeyframePtr>;

#endif  // MAPPING_OCTREE_HPP
