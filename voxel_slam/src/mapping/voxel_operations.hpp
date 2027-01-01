/**
 * @file voxel_operations.hpp
 * @brief 体素切入接口：将点云分配到 OctoTree 哈希地图
 */

#ifndef MAPPING_VOXEL_OPERATIONS_HPP
#define MAPPING_VOXEL_OPERATIONS_HPP

#include <thread>
#include <unordered_map>

#include "mapping/octree.hpp"

void cutVoxel(OctoTreeMap & feat_map,
              PVecPtr pvec,
              int win_count_,
              OctoTreeView & feat_tem_map,
              int wdsize_,
              PLV(3) & pwld,
              std::vector<SlideWindow *> & sws,
              VoxelMapParams * map_params,
              int * mp);

void cutVoxelMulti(OctoTreeMap & feat_map,
                   PVecPtr pvec,
                   int win_count_,
                   OctoTreeView & feat_tem_map,
                   int wdsize_,
                   PLV(3) & pwld,
                   std::vector<std::vector<SlideWindow *>> & sws,
                   VoxelMapParams * map_params,
                   int * mp);

void cutVoxel(OctoTreeMap & feat_map,
              PVec & pvec,
              int wdsize_,
              double jour,
              VoxelMapParams * map_params,
              int * mp);

int match(OctoTreeMap & feat_map,
          Eigen::Vector3d & wld,
          Plane *& pla,
          Eigen::Matrix3d & var_wld,
          double & sigma_d,
          OctoTree *& oc,
          const VoxelMapParams & map_params);

#endif  // MAPPING_VOXEL_OPERATIONS_HPP
