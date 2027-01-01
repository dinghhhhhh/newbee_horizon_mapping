#include <memory>
#include <vector>

#include <Eigen/Core>
#include <gtest/gtest.h>

#include "mapping/octree.hpp"
#include "odometry/point_with_variance.hpp"
#include "common/slam_params.hpp"
#include "mapping/voxel_operations.hpp"

namespace
{
PointVar makePoint(double x, double y, double z)
{
  PointVar pv;
  pv.pnt << x, y, z;
  pv.var = Eigen::Matrix3d::Identity() * 0.001;
  return pv;
}
}  // namespace

TEST(CutVoxelMulti, AllocatesPointsWhenVoxelCountBelowThreadCount)
{
  VoxelMapParams map_params;
  map_params.voxel_size = 1.0;
  WindowSlotMap slots;
  slots.resize(10);

  auto pvec = std::make_shared<PVec>();
  pvec->push_back(makePoint(0.2, 0.2, 0.2));
  pvec->push_back(makePoint(2.2, 0.2, 0.2));

  PLV(3) pwld;
  pwld.push_back(Eigen::Vector3d(0.2, 0.2, 0.2));
  pwld.push_back(Eigen::Vector3d(2.2, 0.2, 0.2));

  OctoTreeMap feat_map;
  OctoTreeView feat_tem_map;
  std::vector<std::vector<SlideWindow *>> sws(5);

  cutVoxelMulti(feat_map, pvec, 0, feat_tem_map, 10, pwld, sws, &map_params, slots.data());

  ASSERT_EQ(feat_map.size(), 2u);
  int allocated_points = 0;
  for (const auto & kv : feat_map)
  {
    ASSERT_NE(kv.second, nullptr);
    EXPECT_NE(kv.second->sw, nullptr);
    allocated_points += kv.second->pcr_add_.N;
  }
  EXPECT_EQ(allocated_points, 2);

  for (auto & pool : sws)
  {
    for (SlideWindow * sw : pool)
    {
      delete sw;
    }
  }
  for (auto & kv : feat_map)
  {
    if (kv.second)
    {
      kv.second->clearSlwd(sws[0]);
    }
  }
}
