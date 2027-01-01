#include <cmath>
#include <vector>

#include <Eigen/Core>
#include <gtest/gtest.h>

#include "common/imu_state.hpp"
#include "mapping/motion_initializer.hpp"

TEST(AlignGravity, UprightGravityStaysFinite)
{
  MotionInitializer initializer;
  std::vector<ImuState> xs(2);
  xs[0].g << 0.0, 0.0, -9.8;
  xs[0].p << 1.0, 2.0, 3.0;
  xs[0].v << 0.1, 0.0, 0.0;
  xs[0].R = Eigen::Matrix3d::Identity();
  xs[1] = xs[0];
  xs[1].p << 1.5, 2.0, 3.0;

  initializer.alignGravity(xs);

  EXPECT_TRUE(xs[0].g.allFinite());
  EXPECT_TRUE(xs[0].R.allFinite());
  EXPECT_TRUE(xs[0].p.allFinite());
  EXPECT_TRUE(xs[0].v.allFinite());
  EXPECT_NEAR(xs[0].g.x(), 0.0, 1e-9);
  EXPECT_NEAR(xs[0].g.y(), 0.0, 1e-9);
  EXPECT_NEAR(std::abs(xs[0].g.z()), 9.8, 1e-6);
  EXPECT_NEAR(xs[0].p.x(), 1.0, 1e-9);
  EXPECT_NEAR(xs[1].p.x(), 1.5, 1e-9);
}

TEST(AlignGravity, TiltedGravityRotatesOntoWorldZ)
{
  MotionInitializer initializer;
  std::vector<ImuState> xs(1);
  xs[0].g << 9.8, 0.0, 0.0;
  xs[0].R = Eigen::Matrix3d::Identity();
  xs[0].p.setZero();
  xs[0].v << 1.0, 0.0, 0.0;

  initializer.alignGravity(xs);

  EXPECT_TRUE(xs[0].g.allFinite());
  EXPECT_NEAR(xs[0].g.x(), 0.0, 1e-6);
  EXPECT_NEAR(xs[0].g.y(), 0.0, 1e-6);
  EXPECT_NEAR(std::abs(xs[0].g.z()), 9.8, 1e-6);
}
