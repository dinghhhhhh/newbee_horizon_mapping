/**
 * @file visual_publisher.hpp
 * @brief SLAM 结果可视化 / 发布输出单例接口
 */

#ifndef IO_VISUAL_PUBLISHER_HPP
#define IO_VISUAL_PUBLISHER_HPP

#include "mapping/octree.hpp"
#include "loop/scan_pose.hpp"
#include "common/slam_runtime.hpp"

/**
 * @class VisualPublisher
 * @brief 里程计 / 轨迹 / 地图发布输出单例
 */
class VisualPublisher
{
public:
  /** @brief 发布 camera_init → aft_mapped 的 TF */
  void pubOdomFunc(ImuState & xc);

  /** @brief 发布当前扫描与轨迹；curvature 记行程，intensity 记会话号 */
  void pubLocaltraj(PLV(3) & pwld,
                    double jour,
                    ImuState & x_curr_,
                    int cur_session,
                    pcl::PointCloud<PointType> & pcl_path_);

  /** @brief 发布边缘化帧组成的当前局部地图，并刷新轨迹点 */
  void pubLocalmap(int mgsize,
                   int cur_session,
                   std::vector<PVecPtr> & pvec_buf_,
                   std::vector<ImuState> & x_buf_,
                   pcl::PointCloud<PointType> & pcl_path_,
                   int win_base_,
                   int win_count_);

  /** @brief 发布多会话先前轨迹，intensity 为会话索引 */
  void pubGlobalPath(std::vector<ScanPoseList *> & relc_bl_buf,
                     CloudId pub_relc,
                     std::vector<int> & ids);

  /** @brief 按关键帧位姿拼接点云并分批发布全局地图 */
  void pubGlobalmap(std::vector<KeyframeList *> & relc_submaps,
                    std::vector<int> & ids,
                    CloudId pub);
};
#endif  // IO_VISUAL_PUBLISHER_HPP
