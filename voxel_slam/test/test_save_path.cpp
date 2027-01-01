#include <filesystem>
#include <string>
#include <vector>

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

std::filesystem::path makeRoot(const std::string & name)
{
  const auto root = std::filesystem::temp_directory_path() / name;
  std::filesystem::remove_all(root);
  return root;
}
}  // namespace

TEST(SavePath, CreatesNestedSessionDirectoryAndKeepsSavingEnabled)
{
  const auto root = makeRoot("voxel_slam_save_path_nested");
  const auto save_dir = root / "nested" / "maps";

  TestSink sink;
  setSlamSink(&sink);

  VoxelSlamConfig config;
  config.savepath = save_dir.string();
  config.bagname = "nested_session";
  config.is_save_map = 1;
  config.previous_map = "";

  VoxelSlamEngine engine(config);

  EXPECT_TRUE(std::filesystem::is_directory(save_dir / "nested_session"));
  EXPECT_EQ(engine.is_save_map_, 1);

  setSlamSink(nullptr);
  std::filesystem::remove_all(root);
}

TEST(SavePath, ExistingSessionDirectoryDisablesSaving)
{
  const auto root = makeRoot("voxel_slam_save_path_exists");
  const auto save_dir = root / "maps";
  std::filesystem::create_directories(save_dir / "existing_session");

  TestSink sink;
  setSlamSink(&sink);

  VoxelSlamConfig config;
  config.savepath = save_dir.string() + "/";
  config.bagname = "existing_session";
  config.is_save_map = 1;
  config.previous_map = "";

  VoxelSlamEngine engine(config);

  EXPECT_EQ(engine.is_save_map_, 0);

  setSlamSink(nullptr);
  std::filesystem::remove_all(root);
}
