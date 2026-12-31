#include "voxel_slam_engine.hpp"

void VoxelSlamEngine::pushImu(const ImuSamplePtr & sample)
{
  sensors_.pushImu(sample);
}

void VoxelSlamEngine::pushLidar(const pcl::PointCloud<PointType>::Ptr & pl_ptr, double t0)
{
  sensors_.pushLidar(pl_ptr, t0);
}

void VoxelSlamEngine::requestFinish(bool finish)
{
  is_finish_.store(finish);
}

void VoxelSlamEngine::start()
{
  running_.store(true);
  // 三条算法线程直接跑引擎成员函数，状态仍由 VoxelSlamEngine 持有。
  thread_loop_ = std::thread(&VoxelSlamEngine::thdLoopClosure, this);
  thread_gba_ = std::thread(&VoxelSlamEngine::thdGlobalmapping, this);
  thread_odom_ = std::thread(&VoxelSlamEngine::thdOdometryLocalmapping, this);
}

void VoxelSlamEngine::stop()
{
  // 停线程与 finish 最终优化分开：卸载时只要求退出，避免 GBA 握手把 join 卡死。
  running_.store(false);
  gba_handshake_.abort();
  if (thread_odom_.joinable())
  {
    thread_odom_.join();
  }
  if (thread_loop_.joinable())
  {
    thread_loop_.join();
  }
  if (thread_gba_.joinable())
  {
    thread_gba_.join();
  }
}
