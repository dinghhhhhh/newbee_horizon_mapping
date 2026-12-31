/**
 * @file odometry_frontend.hpp
 * @brief 里程计前端：同步、初始化、LIO 与局部建图线程入口
 */

#ifndef ODOMETRY_ODOMETRY_FRONTEND_HPP
#define ODOMETRY_ODOMETRY_FRONTEND_HPP

class VoxelSlamEngine;

class OdometryFrontend
{
public:
  explicit OdometryFrontend(VoxelSlamEngine & engine)
  : engine_(engine)
  {
  }

  void run();

private:
  VoxelSlamEngine & engine_;
};

#endif  // ODOMETRY_ODOMETRY_FRONTEND_HPP
