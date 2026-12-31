// Copyright 2023 The Autoware Contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <map>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/clock.hpp>

#include "selected_map_loader.hpp"

namespace newbee::map_loader
{
SelectedMapLoaderModule::SelectedMapLoaderModule(
  std::map<std::string, PCDFileMetadata> pcd_file_metadata_dict,
  PointcloudLoaderLogFunction on_error)
: all_pcd_file_metadata_dict_(std::move(pcd_file_metadata_dict)),
  on_error_(std::move(on_error))
{
}

namespace
{
/// @brief selected 请求的加载计划。
struct SelectedMapLoadPlan
{
  /// @brief 在 metadata 字典中找到、需要加载的 ID。
  std::vector<std::string> map_ids_to_load;
  /// @brief 请求了但字典中不存在的 ID。
  std::vector<std::string> missing_ids;
};

/// @brief 根据请求的 cell_ids 和已知 metadata 生成加载计划。
/// @param request_ids 请求的 map ID。
/// @param pcd_file_metadata_dict 以 map ID 为 key 的 metadata 字典。
/// @return 需要加载的 ID 和缺失的 ID。
SelectedMapLoadPlan createSelectedMapLoadPlan(
  const std::vector<std::string> & request_ids,
  const std::map<std::string, PCDFileMetadata> & pcd_file_metadata_dict)
{
  SelectedMapLoadPlan plan;

  for (const auto & request_id : request_ids)
  {
    const auto selected_map_it = pcd_file_metadata_dict.find(request_id);
    if (selected_map_it == pcd_file_metadata_dict.end())
    {
      plan.missing_ids.push_back(request_id);
      continue;
    }

    const std::string & map_id = selected_map_it->first;
    plan.map_ids_to_load.push_back(map_id);
  }

  return plan;
}
}  // namespace

newbee_map_msgs::msg::PointCloudMapMetaData createMetadata(
  const std::map<std::string, PCDFileMetadata> & pcd_file_metadata_dict)
{
  newbee_map_msgs::msg::PointCloudMapMetaData metadata_msg;
  metadata_msg.header.frame_id = "map";
  metadata_msg.header.stamp = rclcpp::Clock().now();

  for (const auto & ele : pcd_file_metadata_dict)
  {
    const PCDFileMetadata & metadata = ele.second;

    // 当前实现里 map ID 等于 PCD 绝对路径。
    const std::string & map_id = ele.first;

    newbee_map_msgs::msg::PointCloudMapCellMetaDataWithID cell_metadata_with_id;
    cell_metadata_with_id.cell_id = map_id;
    cell_metadata_with_id.metadata.min_x = metadata.min.x;
    cell_metadata_with_id.metadata.min_y = metadata.min.y;
    cell_metadata_with_id.metadata.max_x = metadata.max.x;
    cell_metadata_with_id.metadata.max_y = metadata.max.y;

    metadata_msg.metadata_list.push_back(cell_metadata_with_id);
  }

  return metadata_msg;
}

bool SelectedMapLoaderModule::createResponse(
  GetSelectedPointCloudMap::Request::SharedPtr req,
  GetSelectedPointCloudMap::Response::SharedPtr res) const
{
  const auto load_plan = createSelectedMapLoadPlan(req->cell_ids, all_pcd_file_metadata_dict_);

  // 找不到的 ID 只告警，其余 ID 仍返回。
  if (on_error_)
  {
    for (const auto & missing_id : load_plan.missing_ids)
    {
      on_error_("ID not found: " + missing_id);
    }
  }

  for (const auto & map_id : load_plan.map_ids_to_load)
  {
    const auto metadata_it = all_pcd_file_metadata_dict_.find(map_id);
    if (metadata_it == all_pcd_file_metadata_dict_.end())
    {
      continue;
    }

    const auto & path = metadata_it->first;
    const auto & metadata = metadata_it->second;
    res->new_pointcloud_with_ids.push_back(
      loadPointCloudMapCellWithId(path, map_id, metadata, on_error_));
  }

  res->header.frame_id = "map";
  return true;
}
}  // namespace newbee::map_loader
