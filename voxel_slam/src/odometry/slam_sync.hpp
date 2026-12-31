/**
 * @file slam_sync.hpp
 * @brief 点云/IMU 缓冲与时间同步
 */

#ifndef ODOMETRY_SLAM_SYNC_HPP
#define ODOMETRY_SLAM_SYNC_HPP

#include <deque>
#include <mutex>

#include "ekf_imu.hpp"
#include "imu_sample.hpp"
#include "slam_runtime.hpp"
#include "tools.hpp"

extern std::mutex mBuf;                                      // 缓冲互斥锁
extern std::deque<ImuSamplePtr> imu_buf;                     // IMU 样本队列
extern std::deque<pcl::PointCloud<PointType>::Ptr> pcl_buf;  // 点云队列
extern std::deque<double> time_buf;                          // 点云时间戳队列

extern double imu_last_time;  // 最新 IMU 时间
extern int point_notime_;     // 点云无时间戳标志
extern double last_pcl_time;  // 上一帧点云时间（无时间戳模式）

/** @brief 将 IMU 样本写入同步缓冲 */
void pushImu(const ImuSamplePtr & sample);

/**
 * @brief 将已解析点云写入同步缓冲
 * @param pl_ptr 点云，curvature 为相对扫描时间（秒）
 * @param t0 帧起始时间（秒）
 */
void pushLidar(const pcl::PointCloud<PointType>::Ptr & pl_ptr, double t0);

/**
 * @brief 从缓冲同步一帧点云及其覆盖时间窗内的 IMU
 * @param pl_ptr 输出点云
 * @param imus 输出对齐的 IMU 序列
 * @param p_imu 写入点云起止时间等 EKF 字段
 * @return 同步成功且 IMU 数量充足返回 true
 */
bool syncPackages(pcl::PointCloud<PointType>::Ptr & pl_ptr,
                  std::deque<ImuSamplePtr> & imus,
                  ImuEkf & p_imu);

#endif  // ODOMETRY_SLAM_SYNC_HPP
