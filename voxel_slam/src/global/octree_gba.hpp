/**
 * @file octree_gba.hpp
 * @brief 全局 BA（GBA）用八叉树：层级平面切分与多线程 recut
 *
 * 用于层次 BA / 回环精化：将多关键帧点云体素化后递归切分，
 * 平面体素写入 LidarFactor，供全局位姿图优化。
 */

#ifndef GLOBAL_OCTREE_GBA_HPP
#define GLOBAL_OCTREE_GBA_HPP

#include <thread>
#include <unordered_map>

#include "common/slam_params.hpp"
#include "common/imu_state.hpp"
#include "common/point_cluster.hpp"
#include "common/point_types.hpp"
#include "common/so3.hpp"
#include "common/voxel_downsample.hpp"
#include "common/voxel_index.hpp"
#include "mapping/ba_optimizer.hpp"
#include "odometry/lidar_factor.hpp"
#include "mapping/octree.hpp"
#include "odometry/point_with_variance.hpp"
#include "mapping/voxel_operations.hpp"

/**
 * @class OctreeGBA
 * @brief 全局 BA 八叉树节点
 *
 * 与在线 OctoTree 类似，但不维护滑动窗协方差；
 * 按窗口帧索引存储局部/世界坐标，平面判定后向 LidarFactor 推因子。
 */
class OctreeGBA
{
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  std::vector<PLV(3)> locals, worlds;  // 各窗口帧局部点 / 世界点
  PointCluster pcr_add_;               // 世界系累计点簇
  int layer, octo_state_, wdsize_;     // 层深 / 0=叶 1=已切分 / 窗口长
  OctreeGBA * leaves[8];               // 八叉子节点
  double voxel_center_[3];             // 体素中心
  float quater_length_;                // 四分之一边长
  bool is_plane;                       // 是否判为平面

  float ref;  // 可视化强度标记

  GbaParams * gba_params_ = nullptr;

  OctreeGBA(int _l, int _w, GbaParams * gba_params);
  ~OctreeGBA();

  /** @brief 重置节点以便从对象池复用 */
  void reset(int _l, int _w);

  /** @brief 根据特征值判定平面（阈值依赖层深） */
  bool planeJudge(Eigen::Vector3d & eig_values_);

  /** @brief 向本节点追加一帧局部/世界点对 */
  void push(int ord, Eigen::Vector3d & local, Eigen::Vector3d & world);

  /** @brief 将当前点按下推到八叉子节点（可复用 oct_buf 池） */
  void subdivide(std::vector<OctreeGBA *> & oct_buf);

  /** @brief 递归切分：平面则写入因子，否则继续细分 */
  void recut(LidarFactor & vox_opt, std::vector<OctreeGBA *> & oct_buf);

  /** @brief 收集子树指针到 oct_buf 以便释放/复用 */
  void trasPtr(std::vector<OctreeGBA *> & oct_buf);

  /** @brief 叶节点世界点写入可视化点云 */
  void trasDisplay(pcl::PointCloud<PointType> & pl_send);

  /** @brief 将一帧点云按位姿变换后切入 feat_map */
  static void cutVoxel(std::unordered_map<VoxelLoc, OctreeGBA *> & feat_map,
                       ImuState & xc,
                       pcl::PointCloud<PointType>::Ptr plptr,
                       int win_count_,
                       int wdsize_,
                       GbaParams * gba_params);
};

/**
 * @brief 多线程对 feat_map 中各根体素执行 recut，合并因子结果
 */
void octreeGbaMultiRecut(std::unordered_map<VoxelLoc, OctreeGBA *> & feat_map,
                         LidarFactor & voxhess,
                         int thd_num_);

#endif  // GLOBAL_OCTREE_GBA_HPP
