/**
 * @file loop_closer.hpp
 * @brief 回环线程：STD 检索、ICP 与位姿图
 */

#ifndef LOOP_LOOP_CLOSER_HPP
#define LOOP_LOOP_CLOSER_HPP

class VoxelSlamEngine;

class LoopCloser
{
public:
  explicit LoopCloser(VoxelSlamEngine & engine)
  : engine_(engine)
  {
  }

  void run();

private:
  VoxelSlamEngine & engine_;
};

#endif  // LOOP_LOOP_CLOSER_HPP
