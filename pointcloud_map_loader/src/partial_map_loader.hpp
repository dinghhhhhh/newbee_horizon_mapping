// PartialMapLoaderModule：按 AreaInfo 圆柱区域取出重叠分块。
// 每次返回区域内全部块，不看客户端缓存。

#ifndef POINTCLOUD_MAP_LOADER_PARTIAL_MAP_LOADER_HPP
#define POINTCLOUD_MAP_LOADER_PARTIAL_MAP_LOADER_HPP

#include <map>
#include <string>
#include <vector>

#include <newbee_map_msgs/msg/area_info.hpp>
#include <newbee_map_msgs/srv/get_partial_point_cloud_map.hpp>

#include "utils.hpp"

namespace newbee::map_loader
{
class PartialMapLoaderModule
{
  using GetPartialPointCloudMap = newbee_map_msgs::srv::GetPartialPointCloudMap;

public:
  explicit PartialMapLoaderModule(
    std::map<std::string, PCDFileMetadata> pcd_file_metadata_dict,
    PointcloudLoaderLogFunction on_error = PointcloudLoaderLogFunction{});

  [[nodiscard]] bool createResponse(GetPartialPointCloudMap::Request::SharedPtr req,
                                    GetPartialPointCloudMap::Response::SharedPtr res) const;

private:
  std::map<std::string, PCDFileMetadata> all_pcd_file_metadata_dict_;
  PointcloudLoaderLogFunction on_error_;
};
}  // namespace newbee::map_loader

#endif  // POINTCLOUD_MAP_LOADER_PARTIAL_MAP_LOADER_HPP
