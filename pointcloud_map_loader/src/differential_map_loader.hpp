// DifferentialMapLoaderModule：相对客户端缓存做增减。
// 请求带 AreaInfo 和 cached_ids；响应给出新块以及应删除的 ID。

#ifndef POINTCLOUD_MAP_LOADER_DIFFERENTIAL_MAP_LOADER_HPP
#define POINTCLOUD_MAP_LOADER_DIFFERENTIAL_MAP_LOADER_HPP

#include <map>
#include <memory>
#include <string>
#include <vector>

#include <newbee_map_msgs/msg/area_info.hpp>
#include <newbee_map_msgs/srv/get_differential_point_cloud_map.hpp>

#include "utils.hpp"

namespace newbee::map_loader
{
class DifferentialMapLoaderModule
{
  using GetDifferentialPointCloudMap = newbee_map_msgs::srv::GetDifferentialPointCloudMap;

public:
  explicit DifferentialMapLoaderModule(
    std::map<std::string, PCDFileMetadata> pcd_file_metadata_dict,
    PointcloudLoaderLogFunction on_error = PointcloudLoaderLogFunction{});

  [[nodiscard]] bool createResponse(GetDifferentialPointCloudMap::Request::SharedPtr req,
                                    GetDifferentialPointCloudMap::Response::SharedPtr res) const;

private:
  std::map<std::string, PCDFileMetadata> all_pcd_file_metadata_dict_;
  PointcloudLoaderLogFunction on_error_;
};
}  // namespace newbee::map_loader

#endif  // POINTCLOUD_MAP_LOADER_DIFFERENTIAL_MAP_LOADER_HPP
