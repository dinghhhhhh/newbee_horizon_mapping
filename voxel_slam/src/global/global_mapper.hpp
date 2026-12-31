/**
 * @file global_mapper.hpp
 * @brief 全局建图线程：在线关键帧 BA 与结束时 HBA
 */

#ifndef GLOBAL_GLOBAL_MAPPER_HPP
#define GLOBAL_GLOBAL_MAPPER_HPP

class VoxelSlamEngine;

class GlobalMapper
{
public:
  explicit GlobalMapper(VoxelSlamEngine & engine)
  : engine_(engine)
  {
  }

  void run();

private:
  VoxelSlamEngine & engine_;
};

#endif  // GLOBAL_GLOBAL_MAPPER_HPP
