#include <deque>
#include <filesystem>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <gtest/gtest.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

#include "common/imu_sample.hpp"
#include "common/imu_state.hpp"
#include "common/slam_runtime.hpp"
#include "io/slam_sink.hpp"
#include "common/slam_status.hpp"
#include "engine/voxel_slam_engine.hpp"

namespace
{
class TestSink : public SlamSink
{
public:
  double nowSec() const override
  {
    return 0.0;
  }

  bool ok() const override
  {
    return true;
  }

  void logWarn(const std::string &) override
  {
  }

  void publishTf(const Eigen::Matrix3d &, const Eigen::Vector3d &) override
  {
  }

  void publishTf(const Eigen::Matrix3d &, const Eigen::Vector3d &, double) override
  {
  }

  void publishOdometry(const ImuState &) override
  {
  }

  void appendPath(const ImuState &) override
  {
  }

  void resetPath(const std::vector<ImuState> &) override
  {
  }

  void publishStatus(SlamStatus, const std::string &, double) override
  {
  }

  void publishCloud(CloudId, const pcl::PointCloud<PointType> &) override
  {
  }

  void publishCloud(CloudId, const pcl::PointCloud<pcl::PointXYZI> &) override
  {
  }
};

ImuSamplePtr makeImu(double t)
{
  auto sample = std::make_shared<ImuSample>();
  sample->t = t;
  sample->acc << 0.0, 0.0, 9.8;
  sample->gyr << 0.0, 0.0, 0.0;
  return sample;
}
}  // namespace

TEST(SystemReset, ClearsImuInitFlagSoColdStartRunsAgain)
{
  const auto save_dir = std::filesystem::temp_directory_path() / "voxel_slam_reset_test";
  std::filesystem::create_directories(save_dir);

  TestSink sink;
  setSlamSink(&sink);

  VoxelSlamConfig config;
  config.savepath = save_dir.string() + "/";
  config.bagname = "reset_imu_init";
  config.is_save_map = 0;
  config.previous_map = "";

  VoxelSlamEngine engine(config);
  engine.pl_tree_.reset(new pcl::PointCloud<PointType>());
  engine.odom_ekf_.init_flag_ = true;
  engine.odom_ekf_.init_num_ = 40;
  engine.odom_ekf_.last_pcl_end_time_ = 12.0;
  engine.odom_ekf_.last_imu_ = makeImu(11.9);
  engine.odom_ekf_.mean_acc_ << 0.0, 0.0, 9.8;

  std::deque<ImuSamplePtr> imus;
  imus.push_back(makeImu(20.0));
  engine.systemReset(imus);

  EXPECT_FALSE(engine.odom_ekf_.init_flag_);
  EXPECT_LT(engine.odom_ekf_.last_pcl_end_time_, 0.0);

  engine.odom_ekf_.pcl_beg_time_ = 20.0;
  engine.odom_ekf_.pcl_end_time_ = 20.1;
  pcl::PointCloud<PointType> cloud;
  PointType pt;
  pt.x = 1.f;
  pt.curvature = 0.05f;
  cloud.push_back(pt);
  imus.push_back(makeImu(20.05));
  imus.push_back(makeImu(20.1));

  EXPECT_EQ(engine.odom_ekf_.process(engine.x_curr_, cloud, imus), 0);
  EXPECT_FALSE(engine.odom_ekf_.init_flag_);

  setSlamSink(nullptr);
}
