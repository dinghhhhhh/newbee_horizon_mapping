/**
 * @file slam_status.hpp
 * @brief 建图运行状态，供 diagnostics 发布
 */

#ifndef COMMON_SLAM_STATUS_HPP
#define COMMON_SLAM_STATUS_HPP

enum class SlamStatus
{
  Init,
  Tracking,
  Degraded,
  Reset,
  Finishing
};

#endif  // COMMON_SLAM_STATUS_HPP
