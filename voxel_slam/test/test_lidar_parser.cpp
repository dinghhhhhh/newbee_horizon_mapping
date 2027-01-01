#include <cstdint>
#include <cstring>
#include <vector>

#include <gtest/gtest.h>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/msg/point_field.hpp>

#include "io/lidar_parser.hpp"
#include "common/point_types.hpp"

namespace
{
sensor_msgs::msg::PointField makeField(const std::string & name, uint32_t offset, uint8_t datatype)
{
  sensor_msgs::msg::PointField field;
  field.name = name;
  field.offset = offset;
  field.datatype = datatype;
  field.count = 1;
  return field;
}

sensor_msgs::msg::PointCloud2 makeMid360Cloud(uint32_t point_count, bool with_timestamp)
{
  sensor_msgs::msg::PointCloud2 msg;
  msg.header.stamp.sec = 10;
  msg.header.stamp.nanosec = 0;
  msg.height = 1;
  msg.width = point_count;
  msg.is_bigendian = false;
  msg.is_dense = true;
  msg.fields = {
    makeField("x", 0, sensor_msgs::msg::PointField::FLOAT32),
    makeField("y", 4, sensor_msgs::msg::PointField::FLOAT32),
    makeField("z", 8, sensor_msgs::msg::PointField::FLOAT32),
    makeField("intensity", 12, sensor_msgs::msg::PointField::FLOAT32),
  };
  msg.point_step = with_timestamp ? 20 : 16;
  if (with_timestamp)
  {
    msg.fields.push_back(makeField("timestamp", 16, sensor_msgs::msg::PointField::UINT32));
  }
  msg.row_step = msg.point_step * msg.width;
  msg.data.resize(msg.row_step);

  for (uint32_t i = 0; i < point_count; ++i)
  {
    uint8_t * pt = msg.data.data() + i * msg.point_step;
    float x = 2.f + static_cast<float>(i);
    float y = 0.f;
    float z = 0.f;
    float intensity = 1.f;
    uint32_t rel_ns = i * 1000000u;
    std::memcpy(pt + 0, &x, sizeof(float));
    std::memcpy(pt + 4, &y, sizeof(float));
    std::memcpy(pt + 8, &z, sizeof(float));
    std::memcpy(pt + 12, &intensity, sizeof(float));
    if (with_timestamp)
    {
      std::memcpy(pt + 16, &rel_ns, sizeof(uint32_t));
    }
  }
  return msg;
}
}  // namespace

TEST(LidarParser, MissingTimestampIsRejected)
{
  const auto msg = makeMid360Cloud(4, false);
  pcl::PointCloud<PointType> cloud;
  LidarParseConfig config;
  EXPECT_FALSE(parseMid360Cloud(msg, config, cloud));
  EXPECT_TRUE(cloud.empty());
}

TEST(LidarParser, TruncatedBufferIsRejected)
{
  auto msg = makeMid360Cloud(4, true);
  msg.data.resize(8);
  pcl::PointCloud<PointType> cloud;
  LidarParseConfig config;
  EXPECT_FALSE(parseMid360Cloud(msg, config, cloud));
}

TEST(LidarParser, ValidUint32TimestampParsesRelativeSeconds)
{
  const auto msg = makeMid360Cloud(4, true);
  pcl::PointCloud<PointType> cloud;
  LidarParseConfig config;
  config.blind = 0.1;
  config.point_filter_num = 1;
  ASSERT_TRUE(parseMid360Cloud(msg, config, cloud));
  ASSERT_EQ(cloud.size(), 4u);
  EXPECT_NEAR(cloud.back().curvature, 0.003f, 1e-6);
}

TEST(LidarParser, PrepareDropsFrameWhenAllPointsExceedScanWindow)
{
  pcl::PointCloud<PointType> cloud;
  PointType pt;
  pt.x = 1.f;
  pt.curvature = 0.20f;
  cloud.push_back(pt);
  pt.curvature = 0.25f;
  cloud.push_back(pt);

  EXPECT_FALSE(prepareLidarFrame(cloud));
  EXPECT_TRUE(cloud.empty());
}

TEST(LidarParser, PrepareKeepsSortedInWindowPoints)
{
  pcl::PointCloud<PointType> cloud;
  PointType pt;
  pt.x = 1.f;
  pt.curvature = 0.05f;
  cloud.push_back(pt);
  pt.curvature = 0.01f;
  cloud.push_back(pt);
  pt.curvature = 0.20f;
  cloud.push_back(pt);

  ASSERT_TRUE(prepareLidarFrame(cloud));
  ASSERT_EQ(cloud.size(), 2u);
  EXPECT_LE(cloud.front().curvature, cloud.back().curvature);
}
