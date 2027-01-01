/**
 * @file loop_utilities.hpp
 * @brief Voxel-SLAM 节点侧通用工具：位姿文件读取、内存查询与回环可视化检查
 */

#ifndef LOOP_LOOP_UTILITIES_HPP
#define LOOP_LOOP_UTILITIES_HPP

#include <string>
#include <vector>

#include "global/octree_gba.hpp"
#include "loop/plane_icp.hpp"
#include "loop/pose_graph.hpp"
#include "loop/scan_pose.hpp"
#include "mapping/ba_optimizer.hpp"
#include "odometry/lidar_factor.hpp"
#include "mapping/octree.hpp"
#include "odometry/point_with_variance.hpp"
#include "mapping/voxel_operations.hpp"
#include "common/slam_runtime.hpp"

// Read the alidarstate.txt
/**
 * @brief 从文本文件加载雷达扫描状态序列
 * @param filename 位姿文件路径（空格分隔数值）
 * @param bl_tem 输出 ScanPose 列表（调用方负责释放）
 */
void readLidarstate(std::string filename, ScanPoseList & bl_tem);

/**
 * @brief 读取当前进程常驻内存（VmRSS）
 * @return 内存占用（MB）；失败返回 -1
 */
double getMemory();

/**
 * @brief 将回环 ICP 源/目标点云变换到世界系并发布，便于可视化检查
 */
void icpCheck(pcl::PointCloud<PointType> & pl_src,
              pcl::PointCloud<PointType> & pl_tar,
              CloudId pub_src,
              CloudId pub_tar,
              std::pair<Eigen::Vector3d, Eigen::Matrix3d> & loop_transform,
              ImuState & xx);

#endif  // LOOP_LOOP_UTILITIES_HPP
