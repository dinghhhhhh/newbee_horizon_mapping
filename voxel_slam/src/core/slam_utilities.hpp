/**
 * @file slam_utilities.hpp
 * @brief Voxel-SLAM 节点侧通用工具：位姿文件读取、内存查询与回环可视化检查
 */

#ifndef CORE_SLAM_UTILITIES_HPP
#define CORE_SLAM_UTILITIES_HPP

#include <string>
#include <vector>

#include "loop_refine.hpp"
#include "slam_runtime.hpp"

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

#endif  // CORE_SLAM_UTILITIES_HPP
