#include <deque>
#include <memory>

#include <gtest/gtest.h>
#include <pcl/point_cloud.h>

#include "odometry/ekf_imu.hpp"
#include "common/imu_sample.hpp"
#include "common/point_types.hpp"

namespace
{
ImuSamplePtr makeImu(double t)
{
  auto sample = std::make_shared<ImuSample>();
  sample->t = t;
  sample->acc << 0.0, 0.0, 9.8;
  sample->gyr << 0.0, 0.0, 0.0;
  return sample;
}
}  // namespace

TEST(ImuEkf, TimeRegressionSkipsFrameWithoutExit)
{
  ImuEkf ekf;
  ekf.init_flag_ = true;
  ekf.last_pcl_end_time_ = 2.0;
  ekf.pcl_beg_time_ = 1.0;
  ekf.pcl_end_time_ = 1.1;
  ekf.last_imu_ = makeImu(0.99);
  ekf.scale_gravity_ = 1.0;

  ImuState state;
  state.R = Eigen::Matrix3d::Identity();
  pcl::PointCloud<PointType> cloud;
  PointType pt;
  pt.x = 1.f;
  pt.curvature = 0.05f;
  cloud.push_back(pt);

  std::deque<ImuSamplePtr> imus;
  imus.push_back(makeImu(1.02));
  imus.push_back(makeImu(1.08));

  EXPECT_EQ(ekf.process(state, cloud, imus), 0);
  EXPECT_TRUE(ekf.init_flag_);
}
