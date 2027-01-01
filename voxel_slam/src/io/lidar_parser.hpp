/**
 * @file lidar_parser.hpp
 * @brief Mid360(s) PointCloud2 解析与扫描帧整理
 */

#ifndef IO_LIDAR_PARSER_HPP
#define IO_LIDAR_PARSER_HPP

#include <pcl/point_cloud.h>
#include <sensor_msgs/msg/point_cloud2.hpp>

#include "common/point_types.hpp"

/** @brief 点云解析参数：盲区半径（米）与抽点间隔 */
struct LidarParseConfig
{
  double blind = 0.1;
  int point_filter_num = 3;
};

/**
 * @brief 解析 Mid360(s) PointCloud2，写入相对扫描起点的秒到 curvature
 * @return 字段、布局或缓冲不合法时返回 false，cloud 为空
 */
bool parseMid360Cloud(const sensor_msgs::msg::PointCloud2 & msg,
                      const LidarParseConfig & config,
                      pcl::PointCloud<PointType> & cloud,
                      double & stamp_sec);

inline bool parseMid360Cloud(const sensor_msgs::msg::PointCloud2 & msg,
                             const LidarParseConfig & config,
                             pcl::PointCloud<PointType> & cloud)
{
  double stamp_sec = 0.0;
  return parseMid360Cloud(msg, config, cloud, stamp_sec);
}

/**
 * @brief 按点时间排序，丢掉超过 0.11 s 的点
 * @return 整理后仍有点则返回 true
 */
bool prepareLidarFrame(pcl::PointCloud<PointType> & cloud);

#endif  // IO_LIDAR_PARSER_HPP
