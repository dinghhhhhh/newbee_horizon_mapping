#include "global_mapper.hpp"
#include "voxel_slam_engine.hpp"

void GlobalMapper::run()
{
  engine_.thdGlobalmapping();
}
