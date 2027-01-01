#include <chrono>
#include <filesystem>
#include <future>
#include <string>
#include <thread>

#include <Eigen/Core>
#include <gtest/gtest.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>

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
}  // namespace

TEST(EngineLifecycle, StopReturnsWithoutFinishHandshakeDeadlock)
{
  const auto save_dir = std::filesystem::temp_directory_path() / "voxel_slam_lifecycle_test";
  std::filesystem::create_directories(save_dir);

  TestSink sink;
  setSlamSink(&sink);

  VoxelSlamConfig config;
  config.savepath = save_dir.string() + "/";
  config.bagname = "stop_without_finish";
  config.is_save_map = 0;
  config.previous_map = "";

  VoxelSlamEngine engine(config);
  engine.start();
  std::this_thread::sleep_for(std::chrono::milliseconds(200));

  auto stopped = std::async(std::launch::async, [&engine]() { engine.stop(); });
  const auto status = stopped.wait_for(std::chrono::seconds(3));
  EXPECT_EQ(status, std::future_status::ready);
  if (status != std::future_status::ready)
  {
    FAIL() << "VoxelSlamEngine::stop() did not return within 3 seconds";
  }

  setSlamSink(nullptr);
}
