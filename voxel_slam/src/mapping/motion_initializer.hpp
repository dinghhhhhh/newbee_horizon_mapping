/**
 * @file motion_initializer.hpp
 * @brief Voxel-SLAM 运动初始化：重力对齐、运动补偿与初始窗口建图
 */

#ifndef MAPPING_MOTION_INITIALIZER_HPP
#define MAPPING_MOTION_INITIALIZER_HPP

#include "engine/voxel_slam_engine.hpp"

/**
 * @class MotionInitializer
 * @brief 运动初始化单例工具类
 * 提供重力对齐、帧内运动补偿，以及多帧联合的冷启动初始化流程。
 */
class MotionInitializer
{
public:
  /**
   * @brief 将窗口位姿整体旋转，使重力方向与世界 Z 轴对齐
   * @param xs 待对齐的窗口 IMU 状态序列（就地修改）
   * 重力已平行于 Z 轴或模长接近 0 时保持有限值，不构造退化旋转
   */
  void alignGravity(std::vector<ImuState> & xs);

  /**
   * @brief 按点时间戳用 IMU 反向传播，消除帧内运动模糊
   * @param pl 输入原始点云（curvature 存相对时间，秒）
   * @param pvec 输出机体系点及协方差占位
   * @param xc 当前帧结束时刻状态
   * @param xl 上一帧状态（提供 bias）
   * @param imus 本帧对应 IMU 序列
   * @param pcl_beg_time_ 点云起始时间（秒）
   * @param extrin_para_ 雷达相对 IMU 外参
   */
  void motionBlur(pcl::PointCloud<PointType> & pl,
                  PVec & pvec,
                  ImuState xc,
                  ImuState xl,
                  std::deque<ImuSamplePtr> & imus,
                  double pcl_beg_time_,
                  ImuState & extrin_para_,
                  double scale_gravity,
                  int point_notime);

  /**
   * @brief 多帧联合运动初始化：运动补偿 → 切体素 → 优化 → 收敛判定
   * @return 初始化成功/收敛相关状态码
   */
  int motionInit(std::vector<pcl::PointCloud<PointType>::Ptr> & pl_origs,
                 std::vector<std::deque<ImuSamplePtr>> & vec_imus,
                 std::vector<double> & beg_times,
                 Eigen::MatrixXd * hess,
                 LidarFactor & voxhess,
                 std::vector<ImuState> & x_buf_,
                 OctoTreeMap & surf_map_,
                 OctoTreeView & surf_map_slide_,
                 std::vector<PVecPtr> & pvec_buf_,
                 int win_size_,
                 std::vector<std::vector<SlideWindow *>> & sws,
                 ImuState & x_curr_,
                 std::deque<std::unique_ptr<ImuPreintegration>> & imu_pre_buf_,
                 ImuState & extrin_para_,
                 SlamParams & params,
                 int point_notime);
};
#endif  // MAPPING_MOTION_INITIALIZER_HPP
