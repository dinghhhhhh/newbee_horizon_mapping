/**
 * @file voxel_downsample.hpp
 * @brief 体素质心降采样与最近原点保留降采样
 */

#ifndef COMMON_VOXEL_DOWNSAMPLE_HPP
#define COMMON_VOXEL_DOWNSAMPLE_HPP

#include <unordered_map>

#include "common/point_types.hpp"
#include "common/voxel_index.hpp"

/** @brief 同体素内点取均值，curvature 计点数 */
inline void downSamplingVoxel(pcl::PointCloud<PointType> & pl_feat, double voxel_size)
{
  if (voxel_size < 0.001)
  {
    return;
  }

  std::unordered_map<VoxelLoc, PointType> feat_map;
  float loc_xyz[3];
  for (PointType & p_c : pl_feat.points)
  {
    for (int j = 0; j < 3; j++)
    {
      loc_xyz[j] = p_c.data[j] / voxel_size;
      if (loc_xyz[j] < 0)
      {
        loc_xyz[j] -= 1.0;
      }
    }

    VoxelLoc position((std::int64_t)loc_xyz[0], (std::int64_t)loc_xyz[1], (std::int64_t)loc_xyz[2]);
    auto iter = feat_map.find(position);
    if (iter == feat_map.end())
    {
      PointType pp = p_c;
      pp.curvature = 1;
      feat_map[position] = pp;
    }
    else
    {
      PointType & pp = iter->second;
      pp.x = (pp.x * pp.curvature + p_c.x) / (pp.curvature + 1);
      pp.y = (pp.y * pp.curvature + p_c.y) / (pp.curvature + 1);
      pp.z = (pp.z * pp.curvature + p_c.z) / (pp.curvature + 1);
      pp.curvature += 1;
    }
  }

  pl_feat.clear();
  for (auto iter = feat_map.begin(); iter != feat_map.end(); ++iter)
  {
    pl_feat.push_back(iter->second);
  }
}

/** @brief 保留距体素质心最近的原始点 */
inline void downSamplingClose(pcl::PointCloud<PointType> & pl_feat, double voxel_size)
{
  if (voxel_size < 0.001)
  {
    return;
  }

  std::unordered_map<VoxelLoc, pcl::PointCloud<PointType>::Ptr> feat_map;
  float loc_xyz[3];
  for (PointType & p_c : pl_feat.points)
  {
    for (int j = 0; j < 3; j++)
    {
      loc_xyz[j] = p_c.data[j] / voxel_size;
      if (loc_xyz[j] < 0)
      {
        loc_xyz[j] -= 1.0;
      }
    }

    VoxelLoc position((std::int64_t)loc_xyz[0], (std::int64_t)loc_xyz[1], (std::int64_t)loc_xyz[2]);
    auto iter = feat_map.find(position);
    if (iter == feat_map.end())
    {
      pcl::PointCloud<PointType>::Ptr pl_ptr(new pcl::PointCloud<PointType>);
      pl_ptr->push_back(p_c);
      feat_map[position] = pl_ptr;
    }
    else
    {
      iter->second->push_back(p_c);
    }
  }

  pl_feat.clear();
  for (auto iter = feat_map.begin(); iter != feat_map.end(); ++iter)
  {
    pcl::PointCloud<PointType>::Ptr pl_ptr = iter->second;
    PointType pb = pl_ptr->points[0];
    int plsize = pl_ptr->size();
    for (int i = 1; i < plsize; i++)
    {
      PointType & pp = pl_ptr->points[i];
      pb.x += pp.x;
      pb.y += pp.y;
      pb.z += pp.z;
    }
    pb.x /= plsize;
    pb.y /= plsize;
    pb.z /= plsize;

    double ndis = 100;
    int mnum = 0;
    for (int i = 0; i < plsize; i++)
    {
      PointType & pp = pl_ptr->points[i];
      double xx = pb.x - pp.x;
      double yy = pb.y - pp.y;
      double zz = pb.z - pp.z;
      double dis = xx * xx + yy * yy + zz * zz;
      if (dis < ndis)
      {
        mnum = i;
        ndis = dis;
      }
    }
    pl_feat.push_back(pl_ptr->points[mnum]);
  }
}

#endif  // COMMON_VOXEL_DOWNSAMPLE_HPP
