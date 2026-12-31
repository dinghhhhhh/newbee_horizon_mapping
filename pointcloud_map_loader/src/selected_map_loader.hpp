// SelectedMapLoaderModule：按 cell_id 精确取出指定分块。
// createMetadata 把索引编成 PointCloudMapMetaData，供客户端先拿到全部 ID。

#ifndef POINTCLOUD_MAP_LOADER_SELECTED_MAP_LOADER_HPP
#define POINTCLOUD_MAP_LOADER_SELECTED_MAP_LOADER_HPP

#include <map>
#include <string>
#include <vector>

#include <newbee_map_msgs/msg/point_cloud_map_meta_data.hpp>
#include <newbee_map_msgs/srv/get_selected_point_cloud_map.hpp>

#include "utils.hpp"

namespace newbee::map_loader
{
/// @brief 根据分块包围盒构造对外发布的 metadata 消息。
/// @param pcd_file_metadata_dict 以 map ID 为 key 的 metadata 字典。
/// @return 包含全部已知分块的 PointCloudMapMetaData。
newbee_map_msgs::msg::PointCloudMapMetaData createMetadata(
  const std::map<std::string, PCDFileMetadata> & pcd_file_metadata_dict);

class SelectedMapLoaderModule
{
  using GetSelectedPointCloudMap = newbee_map_msgs::srv::GetSelectedPointCloudMap;

public:
  explicit SelectedMapLoaderModule(
    std::map<std::string, PCDFileMetadata> pcd_file_metadata_dict,
    PointcloudLoaderLogFunction on_error = PointcloudLoaderLogFunction{});

  [[nodiscard]] bool createResponse(GetSelectedPointCloudMap::Request::SharedPtr req,
                                    GetSelectedPointCloudMap::Response::SharedPtr res) const;

private:
  std::map<std::string, PCDFileMetadata> all_pcd_file_metadata_dict_;
  PointcloudLoaderLogFunction on_error_;
};
}  // namespace newbee::map_loader

#endif  // POINTCLOUD_MAP_LOADER_SELECTED_MAP_LOADER_HPP
