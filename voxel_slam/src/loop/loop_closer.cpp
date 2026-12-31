#include "loop_closer.hpp"
#include "voxel_slam_engine.hpp"

void LoopCloser::run()
{
  engine_.thdLoopClosure();
}
