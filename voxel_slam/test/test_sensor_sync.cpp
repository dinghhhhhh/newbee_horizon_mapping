#include <deque>
#include <memory>

#include <gtest/gtest.h>
#include <pcl/point_cloud.h>

#include "odometry/ekf_imu.hpp"
#include "common/imu_sample.hpp"
#include "common/point_types.hpp"
#include "odometry/sensor_sync.hpp"

namespace
{
pcl::PointCloud<PointType>::Ptr makeCloud(float end_time_sec)
{
  auto cloud = std::make_shared<pcl::PointCloud<PointType>>();
  PointType pt;
  pt.x = 1.f;
  pt.y = 0.f;
  pt.z = 0.f;
  pt.curvature = 0.f;
  cloud->push_back(pt);
  pt.curvature = end_time_sec;
  cloud->push_back(pt);
  return cloud;
}

ImuSamplePtr makeImu(double t)
{
  auto sample = std::make_shared<ImuSample>();
  sample->t = t;
  sample->acc << 0.0, 0.0, 9.8;
  sample->gyr << 0.0, 0.0, 0.0;
  return sample;
}
}  // namespace

TEST(SensorSync, EmptyCloudDoesNotCrashAndReturnsFalse)
{
  SensorSync sync;
  ImuEkf ekf;
  pcl::PointCloud<PointType>::Ptr cloud(new pcl::PointCloud<PointType>());
  std::deque<ImuSamplePtr> imus;

  sync.pushLidar(cloud, 1.0);
  sync.pushImu(makeImu(1.2));

  EXPECT_FALSE(sync.syncPackages(cloud, imus, ekf));
}

TEST(SensorSync, MissingImuReturnsFalseWithoutExit)
{
  SensorSync sync;
  ImuEkf ekf;
  auto cloud = makeCloud(0.1f);
  std::deque<ImuSamplePtr> imus;

  sync.pushLidar(cloud, 1.0);
  EXPECT_FALSE(sync.syncPackages(cloud, imus, ekf));
}

TEST(SensorSync, DropsOldestLidarWhenQueueExceedsLimit)
{
  SensorSync sync;
  for (int i = 0; i < 25; ++i)
  {
    sync.pushLidar(makeCloud(0.1f), 1.0 + 0.1 * i);
  }

  EXPECT_EQ(sync.lidarBuffered(), 20u);
  EXPECT_EQ(sync.droppedLidar(), 5u);
}

TEST(SensorSync, DropsOldestImuWhenQueueExceedsLimit)
{
  SensorSync sync;
  for (int i = 0; i < 405; ++i)
  {
    sync.pushImu(makeImu(0.005 * i));
  }

  EXPECT_EQ(sync.imuBuffered(), 400u);
  EXPECT_EQ(sync.droppedImu(), 5u);
}

TEST(SensorSync, WaitsUntilImuCoversScanEndThenSucceeds)
{
  SensorSync sync;
  ImuEkf ekf;
  auto cloud = makeCloud(0.1f);
  std::deque<ImuSamplePtr> imus;

  sync.pushLidar(cloud, 1.0);
  for (int i = 0; i < 6; ++i)
  {
    sync.pushImu(makeImu(1.0 + 0.01 * i));
  }

  EXPECT_FALSE(sync.syncPackages(cloud, imus, ekf));

  sync.pushImu(makeImu(1.12));
  imus.clear();
  EXPECT_TRUE(sync.syncPackages(cloud, imus, ekf));
  EXPECT_GT(imus.size(), 4u);
}
