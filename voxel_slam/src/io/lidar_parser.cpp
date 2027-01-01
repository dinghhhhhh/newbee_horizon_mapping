#include "io/lidar_parser.hpp"

#include <algorithm>
#include <cstdint>
#include <cstring>

#include <rclcpp/time.hpp>
#include <sensor_msgs/msg/point_field.hpp>

namespace
{
double stampToSec(const builtin_interfaces::msg::Time & stamp)
{
  return rclcpp::Time(stamp).seconds();
}

const sensor_msgs::msg::PointField * findField(const sensor_msgs::msg::PointCloud2 & msg,
                                               const char * name)
{
  for (const auto & field : msg.fields)
  {
    if (field.name == name)
    {
      return &field;
    }
  }
  return nullptr;
}

uint32_t datatypeSize(uint8_t datatype)
{
  switch (datatype)
  {
    case sensor_msgs::msg::PointField::INT8:
    case sensor_msgs::msg::PointField::UINT8:
      return 1;
    case sensor_msgs::msg::PointField::INT16:
    case sensor_msgs::msg::PointField::UINT16:
      return 2;
    case sensor_msgs::msg::PointField::INT32:
    case sensor_msgs::msg::PointField::UINT32:
    case sensor_msgs::msg::PointField::FLOAT32:
      return 4;
    case sensor_msgs::msg::PointField::FLOAT64:
      return 8;
    default:
      return 0;
  }
}

bool fieldFits(const sensor_msgs::msg::PointField & field, uint32_t point_step)
{
  const uint32_t size = datatypeSize(field.datatype);
  return size > 0 && field.offset + size <= point_step;
}

float readFloat32(const uint8_t * ptr)
{
  float value = 0.f;
  std::memcpy(&value, ptr, sizeof(float));
  return value;
}

float readIntensity(const uint8_t * ptr, uint8_t datatype)
{
  if (datatype == sensor_msgs::msg::PointField::UINT8)
  {
    return static_cast<float>(*ptr);
  }
  if (datatype == sensor_msgs::msg::PointField::FLOAT32)
  {
    return readFloat32(ptr);
  }
  return 0.f;
}

// curvature 统一成相对扫描起点的秒，供 IMU 去畸变使用。
float pointTimeSec(const uint8_t * ptr, uint8_t datatype, double head_ns)
{
  if (datatype == sensor_msgs::msg::PointField::UINT32)
  {
    uint32_t rel_ns = 0;
    std::memcpy(&rel_ns, ptr, sizeof(uint32_t));
    return static_cast<float>(rel_ns) * 1e-9f;
  }
  if (datatype == sensor_msgs::msg::PointField::FLOAT64)
  {
    double abs_ns = 0.0;
    std::memcpy(&abs_ns, ptr, sizeof(double));
    const double rel_s = (abs_ns - head_ns) * 1e-9;
    return rel_s > 0.0 ? static_cast<float>(rel_s) : 0.f;
  }
  return 0.f;
}
}  // namespace

bool parseMid360Cloud(const sensor_msgs::msg::PointCloud2 & msg,
                      const LidarParseConfig & config,
                      pcl::PointCloud<PointType> & cloud,
                      double & stamp_sec)
{
  cloud.clear();
  stamp_sec = stampToSec(msg.header.stamp);

  const sensor_msgs::msg::PointField * fx = findField(msg, "x");
  const sensor_msgs::msg::PointField * fy = findField(msg, "y");
  const sensor_msgs::msg::PointField * fz = findField(msg, "z");
  const sensor_msgs::msg::PointField * fi = findField(msg, "intensity");
  const sensor_msgs::msg::PointField * ft = findField(msg, "timestamp");
  if (fx == nullptr || fy == nullptr || fz == nullptr || ft == nullptr)
  {
    return false;
  }
  if (msg.point_step == 0 || !fieldFits(*fx, msg.point_step) || !fieldFits(*fy, msg.point_step) ||
      !fieldFits(*fz, msg.point_step) || !fieldFits(*ft, msg.point_step))
  {
    return false;
  }
  if (fx->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
      fy->datatype != sensor_msgs::msg::PointField::FLOAT32 ||
      fz->datatype != sensor_msgs::msg::PointField::FLOAT32)
  {
    return false;
  }
  if (ft->datatype != sensor_msgs::msg::PointField::UINT32 &&
      ft->datatype != sensor_msgs::msg::PointField::FLOAT64)
  {
    return false;
  }
  if (fi != nullptr && !fieldFits(*fi, msg.point_step))
  {
    return false;
  }

  const size_t plsize = static_cast<size_t>(msg.width) * static_cast<size_t>(msg.height);
  if (plsize == 0)
  {
    return false;
  }
  if (msg.data.size() < plsize * static_cast<size_t>(msg.point_step))
  {
    return false;
  }

  const int filter_num = config.point_filter_num < 1 ? 1 : config.point_filter_num;
  const double blind_sq = config.blind * config.blind;
  const double head_ns = stamp_sec * 1e9;
  const uint8_t * base = msg.data.data();
  cloud.reserve(plsize);

  for (size_t i = 0; i < plsize; ++i)
  {
    const uint8_t * pt = base + i * msg.point_step;
    PointType ap;
    ap.x = readFloat32(pt + fx->offset);
    ap.y = readFloat32(pt + fy->offset);
    ap.z = readFloat32(pt + fz->offset);
    ap.intensity = (fi == nullptr) ? 0.f : readIntensity(pt + fi->offset, fi->datatype);
    ap.curvature = pointTimeSec(pt + ft->offset, ft->datatype, head_ns);

    if (static_cast<int>(i) % filter_num == 0)
    {
      if (ap.x * ap.x + ap.y * ap.y + ap.z * ap.z > blind_sq)
      {
        cloud.push_back(ap);
      }
    }
  }
  return !cloud.empty();
}

bool prepareLidarFrame(pcl::PointCloud<PointType> & cloud)
{
  if (cloud.empty())
  {
    return false;
  }

  std::sort(cloud.begin(), cloud.end(),
            [](const PointType & x, const PointType & y)
            {
              return x.curvature < y.curvature;
            });
  while (!cloud.empty() && cloud.back().curvature > 0.11f)
  {
    cloud.points.pop_back();
  }
  cloud.width = static_cast<uint32_t>(cloud.points.size());
  cloud.height = 1;
  return !cloud.empty();
}
