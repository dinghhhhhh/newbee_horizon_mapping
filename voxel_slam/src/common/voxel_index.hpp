/**
 * @file voxel_index.hpp
 * @brief 三维整数体素键及其哈希
 */

#ifndef COMMON_VOXEL_INDEX_HPP
#define COMMON_VOXEL_INDEX_HPP

#include <cstdint>
#include <functional>

constexpr std::int64_t kHashP = 116101;      // 体素哈希素数
constexpr std::int64_t kMaxN = 10000000000;  // 哈希取模上界

/** @brief 三维整数体素网格索引，负半轴向下取整 */
class VoxelLoc
{
public:
  std::int64_t x, y, z;

  VoxelLoc(std::int64_t vx = 0, std::int64_t vy = 0, std::int64_t vz = 0)
  : x(vx),
    y(vy),
    z(vz)
  {
  }

  bool operator==(const VoxelLoc & other) const
  {
    return (x == other.x && y == other.y && z == other.z);
  }
};

namespace std
{
template<>
struct hash<VoxelLoc>
{
  std::size_t operator()(const VoxelLoc & s) const
  {
    return (((hash<std::int64_t>()(s.z) * kHashP) % kMaxN + hash<std::int64_t>()(s.y)) * kHashP) %
             kMaxN +
           hash<std::int64_t>()(s.x);
  }
};
}  // namespace std

#endif  // COMMON_VOXEL_INDEX_HPP
