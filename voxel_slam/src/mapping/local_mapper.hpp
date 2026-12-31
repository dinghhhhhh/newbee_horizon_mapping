/**
 * @file local_mapper.hpp
 * @brief 局部建图：滑窗边缘化与体素再切分
 */

#ifndef MAPPING_LOCAL_MAPPER_HPP
#define MAPPING_LOCAL_MAPPER_HPP

class VoxelSlamEngine;

class LocalMapper
{
public:
  explicit LocalMapper(VoxelSlamEngine & engine)
  : engine_(engine)
  {
  }

  VoxelSlamEngine & engine()
  {
    return engine_;
  }

private:
  VoxelSlamEngine & engine_;
};

#endif  // MAPPING_LOCAL_MAPPER_HPP
