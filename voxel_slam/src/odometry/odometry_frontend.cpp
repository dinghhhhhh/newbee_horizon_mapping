#include "odometry_frontend.hpp"
#include "voxel_slam_engine.hpp"

void OdometryFrontend::run()
{
  engine_.thdOdometryLocalmapping();
}
