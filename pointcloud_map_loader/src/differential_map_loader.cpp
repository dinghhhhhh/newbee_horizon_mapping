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

#include <algorithm>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "differential_map_loader.hpp"

namespace newbee::map_loader
{
DifferentialMapLoaderModule::DifferentialMapLoaderModule(
  std::map<std::string, PCDFileMetadata> pcd_file_metadata_dict,
  PointcloudLoaderLogFunction on_error)
: all_pcd_file_metadata_dict_(std::move(pcd_file_metadata_dict)),
  on_error_(std::move(on_error))
{
}

namespace
{
/// @brief 一次 differential 请求的加载计划。
struct DifferentialMapLoadPlan
{
  /// @brief 当前区域需要新加载的 map ID。
  std::vector<std::string> map_ids_to_load;
  /// @brief 客户端缓存中已不再需要、应当删除的 map ID。
  std::vector<std::string> ids_to_remove;
};

/// @brief 根据查询区域和客户端已缓存 ID 生成 differential 计划。
/// @param area_info 请求加载的区域。
/// @param cached_ids 请求方已经持有的 ID。
/// @param pcd_file_metadata_dict 以 map ID 为 key 的 metadata 字典。
/// @return 需要加载的 ID 和需要删除的 ID。
DifferentialMapLoadPlan createDifferentialMapLoadPlan(
  const newbee_map_msgs::msg::AreaInfo & area_info,
  const std::vector<std::string> & cached_ids,
  const std::map<std::string, PCDFileMetadata> & pcd_file_metadata_dict)
{
  DifferentialMapLoadPlan plan;

  // 先假定缓存里的 ID 都要删。仍落在当前区域内的，再标成保留。
  std::vector<bool> should_remove(static_cast<int>(cached_ids.size()), true);
  for (const auto & ele : pcd_file_metadata_dict)
  {
    const std::string & path = ele.first;
    const PCDFileMetadata & metadata = ele.second;

    // 当前实现里 map ID 等于 PCD 绝对路径。
    const std::string & map_id = path;

    if (!isGridWithinQueriedArea(area_info, metadata))
    {
      continue;
    }

    const auto id_in_cached_list = std::find(cached_ids.begin(), cached_ids.end(), map_id);
    if (id_in_cached_list != cached_ids.end())
    {
      const auto index = static_cast<int>(id_in_cached_list - cached_ids.begin());
      should_remove[index] = false;
    }
    else
    {
      plan.map_ids_to_load.push_back(map_id);
    }
  }

  // 缓存中仍标记为删除的 ID：离开当前区域，或不在本地图索引中。
  for (size_t i = 0; i < cached_ids.size(); ++i)
  {
    if (should_remove[i])
    {
      plan.ids_to_remove.push_back(cached_ids[i]);
    }
  }

  return plan;
}
}  // namespace

bool DifferentialMapLoaderModule::createResponse(
  GetDifferentialPointCloudMap::Request::SharedPtr req,
  GetDifferentialPointCloudMap::Response::SharedPtr res) const
{
  const auto plan =
    createDifferentialMapLoadPlan(req->area, req->cached_ids, all_pcd_file_metadata_dict_);

  for (const auto & map_id : plan.map_ids_to_load)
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

  res->ids_to_remove = plan.ids_to_remove;
  res->header.frame_id = "map";
  return true;
}
}  // namespace newbee::map_loader
